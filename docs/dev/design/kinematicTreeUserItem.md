# The kinematic tree as a user item: concept (revision2026c step RG7.19, #3504)

A design note for the maintainer's evaluation: what a kinematic tree as a user item - a tree whose kinematics and
dynamics are recorded symbolically - would be, where it could make the reinforcement learning of legged robots faster,
what is hard, and a staged proposal. It builds on [userItems2.md](userItems2.md) §4.7 (the tree as ObjectUserBody and
the marker extension E3), [uniformEvaluation.md](uniformEvaluation.md) (ensembles of states as arrays) and
[cudaRoadmap.md](cudaRoadmap.md) stage 6; those are not repeated. It leaves the repository when the steps it proposes
close; what is decided goes into docs/dev/internals/userItems.md.

## 1. What exists

**ObjectKinematicTree** (definitions/itemDefsObjects.py, `className='ObjectKinematicTree'`;
src/ImplObjects/CObjectKinematicTree.cpp). One NodeGenericODE2 of the $n$ joint coordinates and, with `baseNodeNumber`,
a rigid-body node as floating base (#1549; NodeRigidBodyRotVecLG for the explicit solvers). Per link: `jointTypes`
(revolute or prismatic about the local X, Y or Z axis), `linkParents`, `jointTransformations`, `jointOffsets`,
`linkMasses`, `linkCOMs`, `linkInertiasCOM`. The algorithms of Featherstone, written on placements $(\mathbf R,\mathbf p)$
of a link in its parent and pairs of 3-vectors instead of 6x6 Plücker matrices (#2829):

- `RelativePlacement`, `JointMotion`, `JointForce`, `MotionToLink`, `AddForceToParent`, the struct `Inertia` with
  `AddChild` - the per-link building blocks, a `switch` on the joint type;
- `ComputeMassMatrixAndODE2LHS`: from the base to the leaves the placements, velocities and bias accelerations (gravity
  as an acceleration of the base), the link forces $\mathbf I\mathbf a + \mathbf v\times^*\mathbf I\mathbf v$; from the
  leaves to the base the joint forces (recursive Newton-Euler); the mass matrix by composite rigid bodies and a walk to
  the root per joint; with a floating base the base rows by `BaseMotionColumn` and `BaseForce`;
- `AddJointForces`: `jointForceVector`, P and D control towards `jointPositionOffsetVector`,
  `jointVelocityOffsetVector`, and `forceUserFunction(mbs, t, itemNumber, q, q_t)` (recordable: it is in the symbolic
  user function set); `linkForces`, `linkTorques` in global coordinates;
- `ComputeJacobianODE2_ODE2` (#3211): forward differences of the inverse dynamics, own Jacobian only without floating
  base and without forceUserFunction (`GetAvailableJacobians`);
- `PreCompute` and the cache of the link frames (#3229), `thread_local` scratch arrays (`links`, `placements`);
- MarkerKinematicTreeRigid (`ComputeRigidBodyMarkerDataKT`, `ComputeJacobian`, `GetLinkChain`) and SensorKinematicTree
  (`GetOutputVariableKinematicTree`).

The Python side: `Robot.CreateKinematicTree(mbs, forceUserFunction, floatingBase)` in
python/exudyn/robotics/roboticsCore.py builds the tree from `RobotLink`s; with `floatingBase` a rigid body on a
rotation-vector Lie group node carries the mass of the base. python/exudyn/kinematicTree.py has `KinematicTree33` and
`KinematicTree66`, Featherstone's algorithms in numpy (`ComputeMassMatrixAndForceTerms`, `ForwardDynamicsCRB`).

**User items** (userItems2.md §3). ObjectUserBody: mass matrix, forces, position, rotation and their Jacobians of a
local position, the user functions get `qRef`, `qTotal`, `q_t`, `parameters`; one recording per kind, the parameters
per body. MarkerBodyUser: a point of several bodies by position and rotation functions of their coordinates (#3065),
not recorded yet (E3). `UserItemCreator` (python/exudyn/symbolics/userItems.py) creates them with the arguments of the
built-in Create functions and `Record()` replaces the Python functions by symbolic recordings; the functions are written
once for numbers and for `exudyn.symbolic` (`_Functions`, `exudyn.symbolics.kinematics` with a `functions` argument).
`CreateRigidBody` refuses the rotation-vector node (Lie group). `SymbolicSystem` composes the recordings, `SolveExplicit`
integrates them; uniformEvaluationExperiment.py evaluates them as arrays for ensembles.

## 2. The use case and what costs the time

python/Examples/robotics/spotReinforcementLearning.py, `SpotEnv`: Spot as a tree of 12 revolute joints in 4 legs of
depth 3 on a floating base (18 coordinates), P and D control of the joints towards `jointPositionOffsetVector` (the
action, set by `SetObjectParameter` per RL step), 4 contact spheres at the feet against two ground triangles by
GeneralContact (k = 5e4, friction 0.8, `frictionProportionalZone` 0.01), ExplicitEuler with the inverse mass matrix per
body, 100 solver steps of $h = 2\cdot10^{-4}$ s per RL step of 0.02 s. Training: SAC, 20 environments by
`SubprocVecEnv`, one process each.

Measured 2026-11-14 on one core, **on a loaded machine** (a training run in parallel, 90 % CPU load), venvP313,
Exudyn 1.13.635:

| quantity | value |
|---|---|
| one RL step of one SpotEnv (`MapAction2MBS`, `IntegrateStep`, `Output2StateAndDone`) | 1.17 ms |
| of it `IntegrateStep` (100 solver steps) | 1.11 ms, 11.1 us per solver step |
| `SolveDynamic` of the same model, 20000 steps | 11.0 us per step |
| timer `massMatrix` / `ODE2RHS` / the rest | 57 % / 40 % / 3 % |
| of `ODE2RHS`: `Contact:Overall` (bounding boxes 11 %) | 24 % of the step |

So a single environment gives about 900 RL steps per second, and 95 % of it is the C++ solver: the tree (mass matrix
and forces) about 70 %, the contact 24 %. The Python per RL step is 5 %, the Python per solver step nothing.

**The learner, not the simulator, bounds the present training.** The trials of RG19.14.4 (log of 2026-11-13) used
4.6 million samples in 40 minutes with one gradient step per step (about 1900 samples/s from 20 environments) and 1.7
million with four (about 700 samples/s), while 20 environments at 900 steps/s could give 18000. With SAC on the CPU the
gradient steps of the networks dominate; a faster simulator pays only together with a learner that uses many samples
cheaply - PPO with large batches, thousands of environments, the policy evaluated in batches (on the GPU), as in Isaac
Gym, MJX or Brax. This decides what the prototype has to show (§8, question Q1).

## 3. What "the kinematic tree as user item" means

Two readings, which are layers of one concept rather than alternatives:

**A. A user item inside Exudyn.** `UserItemCreator.CreateKinematicTree` with the arguments of
`MainSystemCreateKinematicTree` (or of `Robot.CreateKinematicTree`): an ObjectUserBody on the NodeGenericODE2 of the
joints (and the base node), its mass matrix the composite-rigid-body recording, its forces the Newton-Euler recording
with $\ddot{\mathbf q} = 0$ minus the joint forces (userItems2.md §4.7). It runs in `SolveDynamic` with Python or
symbolic user functions and in `SymbolicSystem`. **It is not faster than the built-in tree**: a recording is evaluated
by the flat-program interpreter of C++, which is slower per operation than the compiled `CObjectKinematicTree`, and a
Python user function far slower. Its value is the validation (the same model with `creator = mbs` and
`creator = UserItemCreator(mbs)`, compared to the bit or a tolerance, R7 of userItems2.md) and the source of the
programs of B.

**B. The recording as a compiled program over an ensemble.** The recursions unrolled for one topology - `linkParents`
and `jointTypes` are Python constants of the recording (rule R1 of userItems2.md, one variant per topology) - give a
flat, branch-free program: inputs $\mathbf q$, $\dot{\mathbf q}$, the parameters (inertias, joint transformations,
control gains, the action), outputs $\mathbf M$, $\mathbf f$, the frames of the links needed by contacts and
observations. For RL **all environments have the same topology and the same program**; only the states and parameters
differ. The program then runs once per environment, the environments being the parallel dimension: SIMD lanes and
cores on the CPU, threads on the GPU, without divergence. This is where the speed is.

A Python ObjectUserBody that calls C++ helpers (`CObjectKinematicTree` functions exposed to Python) would give
neither: it pays the Python call per evaluation and is not recordable. It is not proposed.

## 4. Where the speed-up comes from

| source | gain | condition |
|---|---|---|
| **many environments in one process, as arrays** | removes `SubprocVecEnv` (one process and IPC per environment) and the per-environment Python of the step; observation and reward as numpy over all environments | a VecEnv stepping $N$ trees at once (stable-baselines3 `VecEnv`) |
| **one program per topology, unrolled** | no `switch` per joint, no `thread_local` arrays, the cache logic of #3229 and the solver's assembly gone; constant joint transformations folded (Spot's are mostly axis-aligned), zeros of the mass matrix known | the recording optimized (`Optimize`, R1) |
| **explicit integration with minimal coordinates** | no Jacobian, no Newton; per step one program and one solve of $\mathbf M\ddot{\mathbf q} = \mathbf f$ per environment | contact and control stiffness bound $h$ (§5.6) |
| **the solve by the tree structure** | Spot's $18\times18$ mass matrix has only the base rows and four $3\times3$ leg blocks coupled; a factorization along the tree ($\mathbf L^T\mathbf D\mathbf L$ of Featherstone) or the articulated-body algorithm avoids the dense solve | part of the recording |
| **ensemble on the CPU** | per core several environments by SIMD (AVX2: 4 doubles) | compiled code: Numba (RG14.4) or exported C++ (RG14.5) |
| **ensemble on the GPU** | thousands of environments; the policy on the GPU as well, no copy of the states | CuPy or Numba-CUDA (RG14.3); single precision to be checked |

**Expected numbers (estimates, to be measured by the prototype).** Spot's program: forces about 250 to 300 scalar
operations per link and some 200 for the base, the mass matrix about 150 per link for the composite inertias and 30
per pair of a joint and an ancestor, the base coupling and the solve some 1000 to 2000 - in total $5\cdot10^3$ to
$10^4$ operations before `Optimize`, the foot contact about 100 per foot. Compiled straight-line code at 1 to 2 ns per
operation and per core gives 5 to 20 us - **about the 11 us of the built-in tree, not much better, on one state**.
The numpy levels of uniformEvaluation.md §5 are slower still on the CPU (29 us per state for 7700 operations at 1000
states). The gain on the CPU is therefore a factor of about 2 to 5 at most (SIMD over environments, no solver
overhead, one process); **the large factor is the GPU**: with one thread per environment, $4096$ environments and
$10^4$ operations a step is $4\cdot10^7$ operations, about a millisecond or less on a current GPU even in double
precision - some 0.1 to 0.3 us per environment step against 11 us, a factor of 30 to 100 per machine. That is the
regime of Isaac Gym, MJX and Brax, whose speed is the same mechanism.

## 5. The hard parts

### 5.1 Recursive algorithms with branching topology

The recursions walk parent indices; unrolled for a fixed topology they are a sequence of per-link blocks in the order
of the links (parents before children, as `linkParents` requires), so the tree is straightforward to record - the loop
is Python, executed once at the recording. The hard part is the **size**: the walk to the root per joint in the mass
matrix is $O(n\cdot d)$ ($d$ the depth), the dense solve $O(n^3)$. For Spot ($n = 18$, $d = 3$) the program has
$10^4$ operations; for a humanoid of 30 joints maybe $3\cdot10^4$. `Optimize` merges duplicates; the recordings of
#3085 handle such sizes (the 10-bar chain of uniformEvaluation.md has 7700), but the GPU code from a single
straight-line function of $10^4$ operations is to be checked (register spills, compile time).

### 5.2 Joint types

The six types of `RelativePlacement` are a Python `if` at the recording: a revolute joint about Z gives
$\mathbf R = \mathbf A\,\mathbf R_z(q)$, a prismatic one a translation along a column of $\mathbf A$. Spherical or free
joints inside the tree (not in the built-in tree either) are not proposed; a ball joint is three revolute joints.

### 5.3 Floating base with rotations

The built-in tree takes the base node's coordinates and its $\mathbf G$ matrix; Spot uses the rotation vector on the
Lie group node, which the user items refuse (`CreateRigidBody`), and Euler parameters need their algebraic equation,
which only the implicit path has (cudaRoadmap.md stage 7). For **B** the integrator is its own, so the standard form of
floating-base dynamics is free to choose: the base pose as a position and a unit quaternion (or rotation matrix), the
velocities as the body twist $(\boldsymbol\omega_b, \mathbf v_b)$ in base coordinates - the mass matrix then has no
$\mathbf G$ and no singularity - and the update of the rotation by the exponential map, $\mathbf R \leftarrow
\mathbf R\exp(h\tilde{\boldsymbol\omega}_b)$ (or the quaternion product, normalized), as the Lie group integrators of
lieGroupIntegration.py do. For **A**, inside Exudyn, Euler parameters with the implicit solvers; explicit A runs with a
fixed base or a base on Rxyz (singular at $\pm 90°$ pitch) only, unless the user items accept the Lie group node.

### 5.4 Contact of the feet with the ground

GeneralContact cannot be recorded (search tree, data coordinates). For a foot sphere of radius $r$ at $\mathbf p$ on a
plane $z = z_0$: gap $g = p_z - r - z_0$, normal force $f_n = \max(0, -(k g + d\,\dot p_z))$ only while $g < 0$, the
friction force $-\mu f_n\,\mathbf v_t/\max(|\mathbf v_t|, v_\epsilon)$ (the regularization of
`frictionProportionalZone`) - closed form, branches as `IfThenElse` (R2), about 100 operations per foot, the point
velocity from the link twist. This is the sphere-plane case of the user contacts of userItems2.md §4.5; for an explicit
step no data node is needed. A height field or steps are later variants (the gap of a piecewise plane). The results
differ from GeneralContact to a tolerance (its friction regularization and its triangles), so the comparison is of
trajectories over a short time and of the trained behaviour, not of bits.

### 5.5 Markers, sensors, observations

In **B** the frames of the feet and the base are outputs of the same program - no marker is needed: contacts,
observations (`Output2StateAndDone` reads the base and joint coordinates and the foot heights) and rewards are
computed from these outputs, as array operations over the environments. In **A** a marker on a link is the missing
interface (userItems2.md §4.7, extension **E3**: MarkerBodyUser recorded, the link a Python constant of its variant);
SensorKinematicTree is then a SensorMarker on such a marker. A position Jacobian of a link point is the column walk
of `ComputeJacobian`, recorded, or the one-pass derivative of the marker's position program.

### 5.6 User forces and controllers, and the step size

The PD control of `AddJointForces` is part of the recording; the action is a parameter per environment (the offsets),
the gains parameters per variant. A user controller (a recordable `forceUserFunction`) enters the same way (R5); a
neural policy does not - it runs per RL step outside, on the outputs. The step size of Spot ($h = 2\cdot10^{-4}$ s,
100 steps per RL step) is bound by the stiff contact and the D control on light links (the hips: 0.5 kg); treating the
joint damping implicitly (as MuJoCo's `implicitfast`: $(\mathbf M + h\mathbf D)\,\Delta\dot{\mathbf q} = h\,\mathbf f$,
the same matrix size) could allow a larger $h$ - a factor independent of everything above, to be measured.

### 5.7 Constraints closing loops

A tree has none. Loops (a parallel leg, a four-bar) need joints between links, i.e. markers (5.5) and the algebraic
equations of ObjectJointUser - implicit solvers, or for **B** a penalty or a Baumgarte-stabilized constraint per
environment. Not in the first stages; the target robots (Spot, ANYmal, the arms) are trees.

### 5.8 Derivatives for implicit solvers

Explicit B needs none. A in implicit solvers: the user body's Jacobian is numerical (ObjectUserBody) or the one-pass
derivative of the recordings (SymbolicSystem, symbolicSystem.md §5, option C), without
$\partial(\mathbf M\ddot{\mathbf q})/\partial\mathbf q$ unless the recording of the inverse dynamics with a named
`q_tt` is differentiated (option D, `esym.Jacobian`) - the analogue of `jacobianMassMatrixDerivative` (#3211). For the
GPU, implicit means a batched LU of the Newton matrix per environment; later, if at all.

## 6. Mapping onto the existing interfaces, and alternatives

| need | exists | missing |
|---|---|---|
| tree mass matrix and forces as a body | ObjectUserBody (mass, force, `parameters`, variants #3203) | the recording of the tree (§7 step 2) |
| joint node | NodeGenericODE2 | - |
| floating base | rigid-body nodes; Euler parameters implicit only | Lie group node in user items, or the twist form of B (5.3) |
| marker on a link | MarkerBodyUser (Python only) | E3, the recorded MarkerBodyUser |
| foot contact | sphere-sphere user contact (#3187) | sphere-plane in the recording (5.4) |
| PD control, actions | `parameters`, `SetObjectParameter` without new recording | - |
| ensembles | uniformEvaluationExperiment.py, `SolveExplicit` (one state) | one compiled program per kind over $N$ states (RG14.4 Numba, RG14.3 GPU, RG14.5 export) |
| the RL loop | `OpenAIGymInterfaceEnv` (one environment, one mbs) | a vectorized environment of $N$ states |

**Alternatives.**

1. **Several systems of one SystemContainer in parallel** (RG5.10, coupledSystems.md): the built-in tree unchanged,
   one process with $N$ systems on threads instead of `SubprocVecEnv`. Saves the processes and their IPC, keeps 11 us
   per step per environment; the `thread_local` data and the process-wide `TaskManager::JobIsRunning()` guard of the
   tree (systemContainerParallel.md) are to be solved there anyway. Cheap, CPU only, a factor below 2.
2. **A batched C++ ObjectKinematicTree**: the algorithms of `CObjectKinematicTree` templated on a lane type (a
   structure of arrays of 4 or 8 environments, AVX), with an ensemble solver for $N$ trees. Hand-written C++, CPU only,
   the factor of SIMD (2 to 4); duplicates the item for one purpose and grows the C++ - against rule 10 and the
   direction of RG14.
3. **An external simulator** (MuJoCo/MJX, Brax, Isaac): the speed exists today, but the model leaves Exudyn; not the
   aim of #3504, mentioned as the yardstick.
4. **The recording (A and B), as proposed**: one source of the tree program, which serves Exudyn (validation, the user
   item, SymbolicSystem), the CPU ensemble and the GPU, and follows the decisions of cudaRoadmap.md (recording and flat
   data in Exudyn, scalarizing and arrays in Paradyn).

## 7. Proposed sub-steps (proposals, not plan steps)

1. **This concept**, decided by the maintainer.
2. **The tree recording, fixed base**: a function in exudyn.symbolics (e.g. `kinematicTree.py`) that writes the
   placements, Newton-Euler forces, composite-rigid-body mass matrix and P/D joint forces of a topology with a
   `functions` argument (numbers or `exudyn.symbolic`), on the formulas of `CObjectKinematicTree` in the same order;
   checked against `ComputeMassMatrixAndODE2LHS` (mass matrix and LHS from the built-in item) at random states, for a
   3-link chain and Spot's topology with fixed base; the number of operations after `Optimize` reported.
3. **`UserItemCreator.CreateKinematicTree`** (A, fixed base): ObjectUserBody on the NodeGenericODE2, the topology a
   variant, the link data and control `parameters`; a test model comparing `SolveDynamic` of both creators.
4. **The prototype of B** in docs/dev/design, as uniformEvaluationExperiment.py: the recording of step 2 plus a fixed
   base or the twist-form floating base (5.3) and sphere-plane contact (5.4), written by the `numpy` writer of
   codeExport and compiled by Numba (optional, rule 6) as one function looped over $N$ states, explicit (symplectic)
   Euler. Measured: steps per second for $N = 1, 16, 256, 4096$ on one core and on all cores, against the built-in tree
   (11 us per step, §2); a planar 3-link chain first, then Spot standing. **The go/no-go measurement.**
5. **The floating base in A**: Euler parameters (implicit) and, if wanted, the Lie group node in user items.
6. **The GPU run of the prototype** (with RG14.3): the same program per thread, double and single precision, $N$ up
   to $10^4$; compared to the CPU by a tolerance.
7. **A vectorized Spot environment**: a stable-baselines3 `VecEnv` stepping $N$ Spots as arrays (observation, reward,
   reset per environment by masks), compared with `SpotEnv` on a short trajectory and by a PPO training against the
   SAC trials of RG19.14.4.
8. **Markers on links (E3)** and SensorMarker on them, for A in ordinary models: joints and connectors on a user tree.
9. **Implicit damping of the joints** in the explicit step (5.6), measured for the largest stable $h$.
10. Later and only if a model needs it: Jacobian programs of the tree (option D) for implicit solvers; loops (5.7).

Steps 2 and 4 decide whether the rest is worth it; 3, 5 and 8 serve Exudyn's own models even without the GPU.

## 8. Open questions

**Q1 - the goal: a faster SAC run or a GPU training loop?** Measured: the simulator gives 900 RL steps/s per core,
SAC consumed 700 to 1900 samples/s from 20 environments - the learner dominates (§2). A faster simulator alone changes
little for the present training. *Recommendation*: aim at many environments with an on-policy learner (PPO), the
simulator on the GPU or SIMD; keep SpotEnv as it is for SAC.

**Q2 - which reading first: the user item in Exudyn (A) or the ensemble program (B)?** *Recommendation*: the recording
(step 2) first, then the prototype of B (step 4) before the user item (step 3): A gives no speed, B decides whether
the effort pays. A follows as validation and for ordinary models.

**Q3 - how to compile the program over environments: Numba per kind (RG14.4), exported C++ (RG14.5), or the levels of
RG14.2?** All environments share one topology, so there is no divergence to remove. *Recommendation*: one compiled
function per topology, the environments as the loop or thread dimension - Numba on the CPU, then Numba-CUDA or a CuPy
raw kernel; the levels of uniformEvaluation.md are for systems of many different items, not for this case.

**Q4 - the floating base: rotation vector on the Lie group node, Euler parameters, or quaternion and body twist?**
*Recommendation*: quaternion (or rotation matrix) and body twist with the exponential update in B; Euler parameters in A.
The observation of SpotEnv (the rotation vector of the base) is computed from the quaternion.

**Q5 - the mass matrix solve: dense, along the tree ($\mathbf L^T\mathbf D\mathbf L$), or the articulated-body
algorithm without a mass matrix?** *Recommendation*: the composite rigid bodies with the factorization along the tree,
as it keeps $\mathbf M$ comparable to the built-in tree and is needed for implicit damping (5.6); the articulated-body
algorithm as a variant measured in step 4.

**Q6 - the contact: spheres on a plane, or GeneralContact's triangles?** *Recommendation*: spheres on a plane (and a
height field later); the comparison with the present model to a tolerance.

**Q7 - precision on the GPU.** *Recommendation*: measure double and single; RL is known to train in single precision,
but the stiff contact at $h = 2\cdot10^{-4}$ may not stay stable in it.

**Q8 - where the code lives.** *Recommendation*: as decided in cudaRoadmap.md - the tree recording and the user item in
Exudyn (exudyn.symbolics), the prototype in docs/dev/design, the ensemble arrays and GPU kernels in Paradyn until they
serve every user; the vectorized environment beside `OpenAIGymInterfaceEnv` in exudyn.artificialIntelligence once
step 7 shows it.

**Q9 - the step size.** Independent of the user item, the 100 solver steps per RL step are the largest single factor
in the present cost. *Recommendation*: measure the stable $h$ with implicit joint damping (step 9) and with a softer
contact before or with step 4, as a separate issue if it pays.
