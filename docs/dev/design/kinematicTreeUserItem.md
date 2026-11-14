# The kinematic tree as a user item: concept (revision2026c step RG7.19, #3504)

A design note for the kinematic tree as a **symbolic user item**: its kinematics and dynamics recorded by
`exudyn.symbolic`, created by `UserItemCreator.CreateKinematicTree` with the arguments of `mbs.CreateKinematicTree`.
It covers what the item is, how a floating base on Euler parameters works with explicit and implicit solvers, what is
hard, and the steps. It builds on [userItems2.md](userItems2.md) §4.7 (the tree as ObjectUserBody and the marker
extension E3); that is not repeated. It leaves the repository when its steps close; what is decided goes into
docs/dev/internals/userItems.md.

**Decided (maintainer 2026-11-14):**
- The item is **a kinematic tree as symbolic item**, available in `exudyn.symbolics` like the user rigid body, the
  spring-dampers and the contacts. It is not primarily for reinforcement learning; programs over many states (Numba,
  GPU) are **not part of this development**.
- **Euler parameters in the explicit C++ solvers come first**, before the user item: done in RG7.19.1 (#3507), for
  ObjectRigidBody, the floating base of ObjectKinematicTree and the FFRF objects (§4).
- **The user tree starts without a floating base.** The built-in and the user tree are separate codes, and most models
  can be recorded without one (Spot also on 3P3R joints). Done in RG7.19.2 (#3508).
- **Q1:** only the arguments of `mbs.CreateKinematicTree`; a conversion function in `Robot` later.
- **Q2:** the six joint types of ObjectKinematicTree first; new joint types as an extension point later.
- **Q3:** the Euler parameters in the built-in items: RG7.19.1.
- **Q4:** the Euler-parameter constraint by projection, which works well usually; in C++ users would use the Lie group
  nodes; other constraints lead to implicit equations or are realized by spring-dampers. No Baumgarte term.
- **Q5:** the mass matrix is solved by the solvers. A direct inverse along the tree is a question for the C++ explicit
  solvers first; inverses are hard to include in the symbolic system.
- **Q6:** the user item in `exudyn.symbolics.userItems`, as the other user items.

## 1. What exists

**ObjectKinematicTree** (definitions/itemDefsObjects.py; src/ImplObjects/CObjectKinematicTree.cpp).
- **Coordinates:** one NodeGenericODE2 of the $n$ joint coordinates. With `baseNodeNumber`, a rigid-body node is the
  floating base (#1549).
- **Per link:** `jointTypes` (revolute or prismatic about the local X, Y or Z axis), `linkParents`, `jointHTs`
  (`jointTransformations`, `jointOffsets`), `linkMasses`, `linkCOMs`, `linkInertiasCOM`.
- **Algorithms:** Featherstone's, written on placements $(\mathbf R,\mathbf p)$ of a link in its parent and on pairs
  of 3-vectors instead of 6x6 Plücker matrices (#2829): `RelativePlacement`, `JointMotion`, `JointForce`,
  `MotionToLink`, `AddForceToParent`, `Inertia`; `ComputeMassMatrixAndODE2LHS` (recursive Newton-Euler, composite
  rigid bodies, the base rows by `BaseMotionColumn` and `BaseForce`); `AddJointForces`; `ComputeJacobianODE2_ODE2`.
- **Markers and sensors:** MarkerKinematicTreeRigid and SensorKinematicTree.

**Python:**
- `mbs.CreateKinematicTree(listOfTreeLinks, ...)` (python/exudyn/misc/mainSystemExtensions.py), fixed base; its
  argument processing and the graphics of the links are `_KinematicTreeData`, shared with the user item.
- `Robot.CreateKinematicTree(mbs, forceUserFunction, floatingBase)` (python/exudyn/robotics/roboticsCore.py).
- python/exudyn/kinematicTree.py: `KinematicTree33`, `KinematicTree66`, Featherstone's algorithms in numpy.

**User items** (userItems2.md §3): ObjectUserBody, `UserItemCreator`, `Record()`, `SymbolicSystem` and its solvers.

## 2. What the symbolic tree gives

| property | built-in ObjectKinematicTree | symbolic tree (user item) |
|---|---|---|
| speed of one evaluation | compiled, fastest | recording interpreted by C++ (slower), Python (much slower) |
| joints | six types, fixed | the six types; later a new joint type as a Python function |
| forces | joint forces, PD, one user function | later any recordable expression inside the item |
| floating base | rigid-body node; explicit on the Lie group node and on NodeRigidBodyEP (#3507) | NodeRigidBodyEP, its constraint handled by the solvers (§4) |
| in `SymbolicSystem` | no | yes: composed with other recorded items, exported as code |
| derivatives | numerical (forward differences) | one-pass derivative of the recording |
| as numbers | `KinematicTree33/66` (separate code) | the same functions with numbers |
| validation | - | compared with the built-in tree on the same arguments |

## 3. The item (RG7.19.2, #3508)

`UserItemCreator.CreateKinematicTree(...)` takes the arguments of `mbs.CreateKinematicTree` and creates:
- an ObjectUserBody on the NodeGenericODE2 of the joints;
- **its mass matrix:** composite rigid bodies;
- **its forces:** recursive Newton-Euler with the bias accelerations - gravity as an acceleration of the base -, plus
  the joint forces and the P and D control, as `AddJointForces`;
- **the topology** (joint types, parents): Python constants of the user functions, one variant and one recording per
  topology (`_treeVariants`);
- **the parameters:** the gravity, per link the joint transformation and offset, mass, center of mass and inertia, per
  joint the force, the gains and the offsets (`_TreeParameters`), changed by `SetObjectParameter` without a new
  recording;
- **the drawing:** a graphicsDataUserFunction that moves the graphics of `_KinematicTreeData` into the frames of the
  links.

The recursions follow `CObjectKinematicTree` in the same order, on Python lists of scalars - numbers, or
`exudyn.symbolic.Real` while recorded -, so that a known zero (most components of a joint motion) is no operation. The
composite inertia of a child is added without a division by its mass,
$\mathbf J \mathrel{+}= \mathbf R\mathbf J_c\mathbf R\tp - \tilde{\mathbf p}\widetilde{\mathbf R\mathbf c_m} -
\widetilde{\mathbf R\mathbf c_m}\tilde{\mathbf p} - m_c\tilde{\mathbf p}\tilde{\mathbf p}$, so massless links are
allowed. `linkForces` and `linkTorques` are parameters of a variant of their own (RG7.19.3, #3510); a
`forceUserFunction` is refused, as a Python function cannot be recorded.

**Measured** (userKinematicTreeTest.py, five links with all joint types and two branches): the mass matrix and the
forces agree with the built-in tree to 1e-16 at random states, with the Python functions and recorded; RK44 to 1e-16
and generalized-alpha to 1e-15 after 0.4 s; the frames of the drawing agree with the markers of the built-in tree to
1e-16.

## 4. The floating base on Euler parameters

### 4.1 In the C++ solvers (RG7.19.1, #3507)

A rigid body on Euler parameters $\boldsymbol\theta$ has the rotational mass matrix $\mathbf G\tp\mathbf J\mathbf G$,
singular since $\mathbf G\boldsymbol\theta = \mathbf 0$; the constraint $\boldsymbol\theta\tp\boldsymbol\theta = 1$
supplies the missing equation. Until 1.13.649 the explicit solvers refused the node with its constraint and stopped at
the singular mass matrix without it.

The explicit solvers now take the constraint on the acceleration level as a term of rank one in the mass matrix of the
system, for every node NodeRigidBodyEP with its constraint,

$$
\left(\mathbf M + s\,\boldsymbol\theta\boldsymbol\theta\tp\right)\ddot{\mathbf q}
= \mathbf f - s\,\boldsymbol\theta\,(\dot{\boldsymbol\theta}\tp\dot{\boldsymbol\theta}),
$$

exact because the rows of the Euler parameters in $\mathbf M$ and $\mathbf f$ are $\mathbf G\tp$-projected for every
object (rigid body, tree base, FFRF), and project $\boldsymbol\theta$ onto the unit norm and $\dot{\boldsymbol\theta}$
onto its tangent after each step. $s$ is a third of the trace of the node's block of the mass matrix at the start. The
result equals `SolveExplicit` of `exudyn.symbolics`, which uses a Lagrange multiplier and the same projection, to
9e-16. Documented in the solver section *Euler parameters with explicit solvers*.

### 4.2 The base in the item (RG7.19.4, #3511)

- **The argument** `baseNodeNumber`, a NodeRigidBodyEP, as in ObjectKinematicTree; the mass of the base is a body of
  its own on the node, the base offset a parameter. The user body is on both nodes, the joints first.
- **The base node** is a NodeRigidBodyEP with its constraint. The item has no term of its own: the solvers handle the
  constraint - the implicit ones as algebraic equation, the explicit C++ solvers by §4.1, `SolveExplicit` of
  `exudyn.symbolics` by its multiplier and the projection.
- **The base rows** follow `BaseMotionColumn` and `BaseForce`, which are $\mathbf G\tp$-projected, so the solvers'
  treatment is exact.
- **Measured** (userKinematicTreeFloatingBaseTest.py, four links, two roots, link forces): mass matrix 4e-16 and forces
  0 against ObjectKinematicTree at random states, generalized-alpha 1.3e-14 and RK44 2e-15 after 0.4 s.
- **The numpy prototype** of 2026-11-14 (a free asymmetric top) showed the same: RK4 of order 4 with the norm to 1e-12
  without correction; first-order methods drift at their own error, which the projection removes.

## 5. The hard parts

### 5.1 Joint types

The six types are a Python `if` at the recording. A new joint type is a further function returning a placement and a
motion subspace (later, Q2).

### 5.2 Markers and sensors on links (RG7.19.5, #3513)

Done as (a) of userItems2.md §4.7: `UserItemCreator.AddKinematicTreeMarker(tree, linkNumber, localPosition)`, a
MarkerBodyUser on the tree with the four user functions of a rigid marker, the link a Python constant (one recording
per link and topology), the parameters a copy of those of the tree. SensorMarker replaces SensorKinematicTree. The
position Jacobian is the column walk of `ComputeJacobian`, not a derivative. Measured (userKinematicTreeMarkerTest.py):
position, velocity, rotation and angular velocity against MarkerKinematicTreeRigid 2e-15 at random states; spring-damper,
loads, sensor and a spherical joint closing a loop 1e-11 with generalized-alpha, 3e-15 with RK44 on a floating base,
whose stages are off the unit norm of the Euler parameters: there the velocity of MarkerKinematicTreeRigid is J q_t as
well (#3514). MarkerBodyUser is not yet taken by `SymbolicSystem` (RG7.19.6).

### 5.3 Contact

GeneralContact is not recordable, but its spheres sit on markers (`AddSphereWithMarker`): a sphere on a marker of
AddKinematicTreeMarker acts as on MarkerKinematicTreeRigid (4e-12 after 0.1 s against a ground triangle, #3513).

### 5.4 Derivatives and the mass matrix (RG7.19.6, #3515)

The user body's Jacobian is numerical in Exudyn, or the one-pass derivative of the recordings in `SymbolicSystem`
(symbolicSystem.md §5). SymbolicSystem takes the tree, the MarkerBodyUser of its links and the connectors, distance
constraints and loads on them; measured (userKinematicTreeSymbolicSystemTest.py, fixed and floating base): mass matrix,
right-hand side and constraint equations equal to Exudyn's, the exact Jacobian 4e-13 against central differences, the
numpy code of GetFlatProgram 1e-16, SolveGeneralizedAlpha 1e-13 against SolveDynamic. A joint on the floating base
waits for #3516: on Euler parameters the exact Jacobian of the reaction forces is not yet that of the residual. The mass matrix is solved by the solvers (Q5). A direct inverse along the tree, an $O(n)$
factorization or the articulated-body algorithm, would be a change of the C++ explicit solvers first: ObjectKinematicTree
already gives its inverse with `computeMassMatrixInversePerBody`, by a dense inversion; whether a factorization along the
tree pays is a measurement of its own, not part of this development.

### 5.5 Loops

A tree has none. Loops are joints between links, i.e. markers (5.2) and joints solved by the implicit solvers.

## 6. Steps

| step | what | status |
|---|---|---|
| RG7.19.1 | NodeRigidBodyEP in the explicit C++ solvers (#3507) | done |
| RG7.19.2 | `UserItemCreator.CreateKinematicTree`, fixed base (#3508) | done |
| RG7.19.3 | `mbs.CreateKinematicTree` passes forceUserFunction, linkForces, linkTorques (#3509); the link forces of ObjectKinematicTree corrected and in the user tree (#3510) | done |
| RG7.19.4 | the floating base on NodeRigidBodyEP in the user tree (#3511) | done |
| RG7.19.5 | markers on the links (E3), SensorMarker, contacts (#3513) | done |
| RG7.19.6 | the tree in `SymbolicSystem`: composed, one-pass Jacobian, export (#3515) | done |

Later, not in this development: a conversion function in `Robot`, new joint types, forces inside the item.
