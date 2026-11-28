# The export of the equations of motion: what is open (#3520, #3524)

A design note of the open parts of the export of a `SymbolicSystem` (revision1.15 step RG14.7 and the proposal of
section 3). The export as built - the composed form, `SymbolicSystem.Export`, `ExportSystem`, `CompileExport`,
`CompiledSystem`, the exported steps, Jacobians and outputs, the measurements and the decisions - is in
[internals/symbolicSystem.md](../internals/symbolicSystem.md) section 7, the user side in the manual, *Export of the
equations*. Uses: the CPU reference of the GPU work (cudaRoadmap.md, stage 11), model-based control and embedded code,
fast evaluation from Python.

## 1. Form B: per kind (revision1.15 step RG14.7, #3524)

**A. Composed** (built): one function of all results, unrolled over all objects - the right form for systems of few,
different objects, where the composition removes the duplicates. Its size grows with the number of objects, so it does
not suit 10^4 particles.

**B. Per kind** (open): one function per kind, of the coordinates and the parameters of one object, plus the LTG table,
the parameter table and a loop that scatters into the global vectors and matrices. This loop is what a GPU kernel does
(uniformEvaluation.md section 1). The size grows with the number of kinds, not of objects. A connector kind contains the
marker kinematics of the body kinds it connects, as in `SymbolicSystem`. The kinds of `SymbolicSystem` are objects of
one type with the same pattern of markers, each with its LTG table and its parameter table, which together are the
per-kind structure. For a robot as user kinematic tree both forms are the same, since a kind there has one object.

- `SymbolicSystem.Export(form='kinds')`, with the same scalar writer as the composed form (`codeExport.Scalarize`,
  `WriteScalarProgram`), the CPU reference and the input of the GPU stages of the uniform evaluation (CuPy, Numba);
  together with the GPU stages (revision1.15 step RG14.3) (maintainer 2026-11-15).
- The block logic of the mass matrix of section 3.4 per object.

## 2. Missing in the composed form

- The conversion of `SensorNode` and of the other sensors (only `SensorMarker` is converted).
- The implicit step for algebraic equations other than those of the Euler parameters (joints between items), and the
  explicit step with joints (section 3.4, point 5).

## 3. The directory, the memory of the steps and the mass matrix solve (proposal, 2026-11-16)

This section reviews `python/Examples/symbolicSystemExportRobot.py` and the `TX2.cpp` it generates (#3520). The
measurements use the export of that example (TX2-90L, 6 ODE2 coordinates, M dense with 36 of 36 entries), venvExuP313,
and MSVC 14.44 with `/O2`, as `CompileExport` sets it. The decisions it needs are E1-E5 in section 3.6.

### 3.1 The directory of the export

**What is.**
- The example writes to `tempfile.mkdtemp()` (`symbolicSystemExportRobot.py:48`), and so does the test model
  (`symbolicSystemExportTest.py:76`). No reason for this is recorded.
- The real constraint is in the docstring of `CompileExport` (`systemExport.py:782-783`): a library that is loaded
  cannot be written again.
- Checked: in one Python process, `CompiledSystem(files)` followed by another `CompileExport(files)` fails on Windows
  with `link.exe ... exit code 1104`, because the DLL is locked. After `_ctypes.FreeLibrary(handle)` the link works.
- A fresh `mkdtemp` per run avoids the lock, but it leaves a new directory in the user's temp folder on every run, and
  nothing removes it.

**What a fixed directory under `solution/` meets.**
- **Two runs in one Spyder session**, the usual way of using Exudyn: the second `CompileExport` fails to link, because
  the first run's `TX2.dll` is still loaded. This is the only real conflict.
- **The runners:** `RunExamplesInParallel` gives every example its own `exudyn.config.outputDirectory`
  (`testRunnerTools.py:988`), and pytest gives one to each worker (`conftest.py:35`). `OutputFilePath('solution/...')`
  follows that setting, so parallel runs and the two modules (regular, fast) never share the directory.
- **Cleanup:** `python/Examples/solution/` is already ignored by git. The compiled files (`.obj`, `.lib`, `.exp`,
  `.dll`, 1.6 MB for TX2) stay there like the other solution files.

**Proposal.**
1. The example writes to `OutputFilePath('solution/exportTX2')`, the convention of all examples. It follows
   `EXUDYN_OUTPUTDIRECTORY` as well.
2. `CompileExport` skips the compilation when the library exists and was compiled from the same `name.cpp`. It knows
   this from a hash of the source, stored in `name.json` at compile time. A second run of an unchanged example then needs
   no link, so the locked DLL is no obstacle; this is the common case in Spyder, and it also saves the 2 s of the
   compiler.
3. **A changed source while the old library is loaded:** `CompiledSystem.Close()` drops its function pointers and calls
   `FreeLibrary`/`dlclose`. In this case `CompileExport` gives a message ("the library is loaded by this process:
   Close() the CompiledSystem or restart Python") instead of the bare linker exit code 1104.
4. **The test model** exports several systems under fixed names and must not depend on the files of a previous run. It
   keeps `mkdtemp`, or uses `OutputFilePath('solution/symbolicSystemExportTest')` once point 2 exists.

### 3.2 The allocations of the generated steps

**What is.** The table lists the heap blocks of `TX2.cpp` as generated. The generator lines are in
`python/exudyn/symbolics/systemExport.py`.

| function | heap blocks per call | generator line |
|---|---|---|
| `TX2_Accelerations` | 4: `f(n), values(nnzM), A(m*m), b(m)` | 382 |
| `TX2_StepExplicitEuler` | 1: `a(n)`, plus 4 of Accelerations = **5** | 445 |
| `TX2_StepRK4` | 8: `k1..k4, g, v2..v4`, plus 4 x 4 of Accelerations = **24 per step** | 456 |
| `TX2_SolveDense` | 0: it takes the vectors of the caller | 555 |
| `TX2_Residual` (static) | 2: `f(n), values(nnzM)` | 588 |
| `TX2_StepGeneralizedAlpha` | **about 12 per step** at 1 iteration:<br>5 at entry (`r, f, values, Jq, Jqt`), plus `J.assign`, `A = J` and `b = r` in the first iteration, plus 2 per residual (iterations + 1) | 639 |
| `TX2_SimulateGeneralizedAlpha` | 3 once (`q_tt, aAlgorithmic, z`), plus 4 of the initial Accelerations | 695 |
| `TX2_ODE2RHS_massMatrix<Real>`, the Jacobians, the outputs | 0: scalar code writing into the arrays of the caller | codeExport |

**Measured.** The same `TX2.cpp`, with every per-step `std::vector` replaced by a local array of the size the header
gives (the sizes are compile-time constants). 20 000 steps, best of 7:

| | `std::vector` (as generated) | local arrays | |
|---|---|---|---|
| `TX2_Simulate`, RK44 | 1.44 us/step | 0.95 us/step | -34 % |
| `TX2_SimulateGeneralizedAlpha` | 2.46 us/step | 1.61 us/step | -35 % |

The results are bitwise equal: the same q after 20 000 steps, and the same Newton iterations and Jacobians. So for a
6-coordinate robot a third of the step time is spent in the allocator.

**Modified Newton.** `TX2_StepGeneralizedAlpha` with `useModifiedNewton` keeps the Jacobian only within one step: the
local vector `J` ends with the call, so 20 000 steps compute 20 000 Jacobians. It also copies and factorizes `A = J` in
every iteration. So the modified method saves the evaluation of the Jacobian within a step, but never its
factorization. Exudyn's own modified Newton method keeps the Jacobian over steps until convergence gets slow. Both
behaviours need memory that outlives a call, which is the workspace of section 3.3.

### 3.3 The workspace: one memory carrier per model

Every size the steps need is known at export time: n, nAE, m, the nonzeros of M and of the Jacobians, and, with section
3.4, the nonzeros of the factors and the blocks. So the workspace can always be a struct of plain fixed-size arrays,
with no `std::vector`. A size limit (64 KB proposed, about n ≤ 60 with a dense J and its LU) decides only whether the
`Simulate` functions put the workspace on the stack or allocate it once. It does not affect correctness.

```cpp
//the workspace of TX2: all memory of the steps - the scratch of the accelerations, of RK44 and of Newton's method, and
//the Jacobian with its factorization, which the modified Newton method keeps between steps; plain arrays, so that C,
//C++ and ctypes see the same layout; one workspace per thread, initialized by TX2_InitWorkspace
static const int TX2_m = TX2_nODE2 + TX2_nAE;
typedef struct TX2_Workspace
{
    double f[TX2_nODE2];
    double massValues[TX2_massMatrix_nonzeros];
    double A[TX2_m*TX2_m];                     //dense; with 3.4: the factors of the blocks or the tree
    double b[TX2_m];
    double k[4][TX2_nODE2], g[TX2_nODE2], v[3][TX2_nODE2];          //RK44
    double r[TX2_m];                                                 //Newton's method of generalized-alpha
    double Jq[TX2_ODE2RHS_q_nonzeros], Jqt[TX2_ODE2RHS_q_t_nonzeros];
    double LU[TX2_m*TX2_m];                    //the factorized Jacobian, kept between steps
    int pivots[TX2_m];
    int jacobianValid;                         //0: compute and factorize at the next iteration
    double jacobianH;                          //the step size of the factorized Jacobian; another h invalidates it
} TX2_Workspace;

extern "C" int  TX2_WorkspaceSize();                    //sizeof(TX2_Workspace), for callers allocating it (ctypes)
extern "C" void TX2_InitWorkspace(TX2_Workspace* w);    //zeroes it, jacobianValid = 0
extern "C" int TX2_Accelerations(TX2_Workspace* w, const double* q, const double* q_t, double t, const double* p, double* a);
extern "C" int TX2_StepRK4(TX2_Workspace* w, double* q, double* q_t, double t, double h, const double* p);
extern "C" int TX2_StepGeneralizedAlpha(TX2_Workspace* w, double* q, double* q_t, double* q_tt, double* aAlgorithmic,
                                        double* z, double t, double h, const double* p, const double* settings, int* statistics);
//w == nullptr: a workspace of their own, on the stack if it is small, else one block per simulation - never per step
extern "C" int TX2_Simulate(TX2_Workspace* w, int method, double* q, double* q_t, double t0, double h, int steps,
                            const double* p, int writeEvery, double* output);
```

**Its rules.**
- **State and scratch apart.** The state of the method (q, q_t, q_tt, aAlgorithmic, z) stays in the arguments, owned by
  the caller. The workspace holds only scratch and cached factorizations. Re-initializing it at any time changes
  nothing in the solution except the reuse of the Jacobian.
- **A struct in the header, not an opaque handle.** The layout is visible: a C or C++ caller declares
  `TX2_Workspace w;`, or an array of them for threads, and ctypes allocates `TX2_WorkspaceSize()` bytes. An opaque
  handle with Create/Destroy would hide the memory, and it forces a heap allocation even for small models.
- **No hidden state.** No `static` and no `thread_local` buffers. A static buffer is not reentrant. A `thread_local`
  one costs a lookup on every access and lives as long as the DLL.
- **Threads.** The pure functions (`TX2_ODE2RHS_massMatrix<Real>`, the Jacobians, the outputs) take no workspace and are
  reentrant. A step function is reentrant for distinct workspaces, so an ensemble of 64 trajectories on 8 threads takes
  `TX2_Workspace w[8]`.
- **The template functions are unchanged**, also for an AD number type. The workspace belongs to the double-only step
  code.
- **Python.** `CompiledSystem` allocates one workspace as a numpy array and calls `InitWorkspace`. `Simulate`, and any
  loop over the steps in Python, pass it to the steps. So a `CompiledSystem` is not thread-safe by itself, which is
  documented, as for other solver objects.
- **Tests.**
  - The existing comparisons of `Simulate` with `SolveExplicit` and `SolveGeneralizedAlpha` stay bitwise equal, as the
    measurement of 3.2 shows.
  - A new check calls the steps in a Python loop with one workspace.

### 3.4 The mass matrix solved per body and along the kinematic tree

**What is, in the C++ core.**
- **The option and its assembly.** `timeIntegration.explicitIntegration.computeMassMatrixInversePerBody`
  (`structureDefsSimulationSettings.py:674`) is read by the explicit solver (`CSolverExplicit.cpp:98`). With it,
  `CSystem::ComputeMassMatrix(..., computeInverse=true)` (`CSystem.cpp:53-130`) asks every active body for its local
  mass matrix, already inverted. It adds that inverse into the system matrix at the body's LTG indices, and the
  accelerations are then a product with the matrix, not a solve (`CSolverExplicit.cpp:752-759`). With a constant mass
  matrix this is done once (`:113-117`), else at every evaluation (`:672`).
- **Which bodies qualify** is decided by each body itself, not by a check of the system:
  - The mass points and `ObjectRigidBody2D` invert their diagonal (`CObjectMassPoint.cpp:39`,
    `CObjectRigidBody2D.cpp:74`).
  - `ObjectRigidBody` inverts its block of at most 7 x 7 (`InvertWithMaxSize`, `CObjectRigidBody.cpp:228`).
  - `ObjectSolidFEM` takes the inverse of its lumped nodal masses (`itemDefsObjects.py:7530`).
  - The ANCF elements, the geometrically exact beams, the FFRF objects, `ObjectGenericODE2` and `ObjectGenericDAE`
    refuse the option (`CHECKandTHROW(!computeInverse, ...)`).
- **The system has no check of shared coordinates**: two bodies on one node give a wrong result, as the description of
  the setting says (`structureDefsSimulationSettings.py:676`).
- **Euler parameter nodes are refused** with the option (`CSolverExplicit.cpp:101-110`, #3507), because their constraint
  enters the mass matrix of the system.
- **The dense default** stores the inverse as an n x n matrix, so every step costs $O(n^2)$ (the warning at
  `CSolverBase.cpp:330`, #2400). With `EigenSparse` the product is block-diagonal and sparse.
- **`ObjectKinematicTree`** builds its mass matrix by composite rigid bodies and its forces by recursive Newton-Euler
  (`CObjectKinematicTree.cpp:231`, `:552`). With the option it inverts that matrix densely (`InvertSpecial`,
  `CObjectKinematicTree.cpp:46-57`), so a tree is one block of $O(n^3)$ for the per-body inverse.
- **There is no articulated-body algorithm** in the core. `exudyn.kinematicTree` has `ForwardDynamicsCRB`
  (`kinematicTree.py:241`), also by composite rigid bodies and a dense solve.

**What is, in `exudyn.symbolics`.**
- `_MassMatrixSolver` with `perBody` (`symbolics/solvers.py:52-90`) takes `MassMatrixBlocks()`, inverts each block with
  `np.linalg.inv` and multiplies with `einsum`. It refuses blocks that share a coordinate (`:64-68`).
- **The blocks.** `MassMatrixBlocks` (`systemModel.py:1671`) gives one block per body, per kind (the LTG table and the
  n x n matrices). `Equations(massMatrixBlocks=True)` (`systemModel.py:1971`) records them, so they can be part of the
  composed program.
- **The user kinematic tree** of `UserItemCreator` builds its mass matrix by composite rigid bodies, from the leaves to
  the base (`userItems.py:373-420`). Its floating base has its 7 coordinates **after** the joints.
- **The export** knows neither path. `TX2_Accelerations` (`systemExport.py:379`) assembles the dense
  $[\Mm\ \Cm\tp; \Cm\ \mathbf{0}]$, with the Euler parameter rows, and solves it by Gauss elimination with partial
  pivoting. The inverse per body that the design named for the driver does not exist.

**How the export can do the same.** M splits into blocks of the bodies, and inside a tree into the pattern of its
branches. Both are known at export time:
- the pattern of M (the export writes it to the header);
- the LTG of each body (`MassMatrixBlocks`);
- the Euler parameter nodes;
- whether the mass matrix is constant (`IsMassMatrixConstant`).

The proposal is one mechanism for both cases, found from the pattern, with nothing special per item:

1. **The blocks.** The connected components of the graph of the pattern of M are the independent blocks. For bodies on
   their own nodes these are the bodies. For the user kinematic tree the tree is one block.
   - The Euler parameter row of a node lies within the block of its body, so each block is solved with its own
     bordered system, of size 7 + 1 for a rigid body on Euler parameters.
   - Unlike Exudyn's option, there is no restriction and no wrong result: a shared node simply joins two bodies into one
     block.
2. **Within a block, the elimination order with the least fill**, computed at export time, where n is small and this is
   cheap: natural order, reversed order, or a minimum-degree order of the graph.
   - For a tree with its coordinates ordered parent before child, eliminating from the leaves to the root gives **no
     fill-in**. This is the branch-induced sparsity, and it needs nothing but the pattern.
   - For the user tree, whose base comes after the joints, the minimum-degree order finds it as well.
   - ANYmal confirms the pattern: 253 nonzeros of 361 = the 7 x 7 base block (49) + 4 legs x 3 joints coupled to the
     7 base coordinates (4 x 3 x 7 x 2 = 168) + 4 leg blocks of 3 x 3 (36).
3. **The code.** `name_FactorMass(values, L, D)` and `name_SolveMass(L, D, b)` are emitted as unrolled scalar code:
   LDLᵀ without pivoting, since M is symmetric positive definite, over the nonzeros of L only, with no loops and no
   memory but the workspace.
   - A block of a constant mass matrix is factorized once per simulation and kept in the workspace.
   - With `parameters='numbers'` and a constant block, the factor can be written as constants at export time.
4. **The Euler parameters by the Schur complement** instead of the indefinite bordered matrix:
   - solve $\Mm\av_0 = \fv$ and $\Mm\mathbf{Y} = \Cm\tp$;
   - form $\mathbf{S} = \Cm\mathbf{Y}$, one row per node;
   - solve $\mathbf{S}\zv = \Cm\av_0 + 2|\dot{\mathbf{p}}|^2$;
   - set $\av = \av_0 - \mathbf{Y}\zv$.

   The factorization of M is reused. With blocks, $\mathbf{S}$ couples only the nodes of one block.
5. **Joints between bodies** (nAE > 0, implicit step):
   - The Jacobian of the step, $\beta'\Mm - \fv_{\qv} - \gamma'\fv_{\dot\qv}$, is not block-diagonal: springs and
     controllers couple the bodies, so the per-body blocks hold for M and the explicit step only.
   - For the reduced system of an explicit step with joints, the Schur complement of point 4 holds with $\Cm$ of the
     joints: $\mathbf{S} = \Cm\Mm^{-1}\Cm\tp$ of size nAE, cheap when $\Mm^{-1}$ is cheap.
   - The export's explicit step handles only the constraint of the Euler parameters today.
6. **An articulated-body algorithm** is not possible from M and f. After `Scalarize` the recursion is gone, and the
   algorithm needs the joint axes and the link inertias.
   - It would come from the item: the user kinematic tree would record a function `accelerations(q, q_t, t)`, an ABA
     in the recordable style of its other user functions, and the export would take it instead of `ODE2RHS` and
     `massMatrix`.
   - For a floating base on Euler parameters, the ABA works on the twist, not on the derivatives of the parameters.
     That is another formulation, still to be decided.

**Estimated cost of solving for the accelerations, per call.**
- *Dense* is the elimination with partial pivoting as it is now, $\frac{2}{3}m^3$ plus the solves.
- *Blocks / tree* is the proposal of points 1-4.
- The operations of f and M are given for comparison; all values are flops and estimates, not measurements.

| system | m | dense, now | blocks / tree | f and M |
|---|---|---|---|---|
| TX2-90L, 6 joints (a chain: M is dense) | 6 | about 220 | about 110 (LDLᵀ instead of pivoted LU) | 1 305 |
| ANYmal, 12 joints + floating base on Euler parameters | 19 + 1 | about 5 700 | about 1 100 (factor about 600, the solves with the Schur row about 500) | 5 071 |
| a chain of 10 rigid bodies on Euler parameters, springs | 70 + 10 | about 340 000 | about 4 000 (10 blocks 7 + 1) | about 10 000 |
| 100 mass points with springs | 300 | about 1.8e7 | 300 divisions; with a constant M, 300 multiplications | about 3 000 |
| a mesh of solid elements, consistent mass | large | - | no gain: one block, the fill of a sparse factorization; with a lumped mass, diagonal | - |

What it shows:
- For TX2 there is nothing to gain beyond LDLᵀ, a few percent of the step.
- For a floating-base tree, the solve drops from about the cost of f and M to a fifth of it.
- For decoupled bodies, the dense solve of today dominates by orders of magnitude, and so does its memory: the dense
  $m^2$ arrays of `TX2_Accelerations` are 0.7 MB for 300 coordinates, on the heap at every call.
- The composed form A is not meant for meshes. The per-kind form B (revision1.15 step RG14.7, #3524) gets the same block logic per object.

### 3.5 The order

The workspace (3.3) comes first: it pays for every model, and the cached factors of 3.4 need it. The blocks and the
tree factorization (3.4, points 1-4) come second; they pay for floating bases, for decoupled bodies, and for n beyond
about 15. Joints in the explicit step (point 5) and the ABA (point 6) follow only if a measurement asks for them.

### 3.6 Decisions for the maintainer

| # | question | recommendation |
|---|---|---|
| E1 | The directory: `OutputFilePath('solution/exportTX2')` with the skip of an unchanged compile and `CompiledSystem.Close()` (3.1, points 1-3)? The test model on `mkdtemp` or on `solution/`? | Yes to 1-3. The test model stays on `mkdtemp`. |
| E2 | The workspace as a struct in the header, not an opaque handle? The stack limit of the `Simulate` functions? | A struct in the header. The stack up to 64 KB, else one allocation per simulation. |
| E3 | Keeping the Jacobian over steps in the modified Newton method: an option with today's behaviour as the default, or `SolveGeneralizedAlpha` in Python changed to the rule of Exudyn's C++ solver? | An option, with today's behaviour as the default, so that the comparison with the Python solver stays exact. |
| E4 | $\Mm^{-1}\fv$ by the blocks and the tree factorization found from the pattern of M (3.4, points 1-4), as a step after the workspace, measured on ANYmal, a chain of rigid bodies and mass points? | Yes. One mechanism from the pattern for blocks and trees; no option like `computeMassMatrixInversePerBody` is needed, since it is exact and never worse than dense. |
| E5 | The ABA, recorded by the user kinematic tree (3.4, point 6), and the joints in the explicit step (point 5)? | Neither now. Only if the measurement of E4 shows the solve still dominating for large trees. |

**Proposed sub-steps** (numbered when agreed):

| content | depends on |
|---|---|
| the directory, the skip of an unchanged compile, `CompiledSystem.Close()` and its message (E1) | - |
| the workspace: the struct, `WorkspaceSize`/`InitWorkspace`, the steps taking it, `CompiledSystem` holding one, no `std::vector` left in the generated code (E2) | - |
| the modified Newton method over steps as an option (E3) | the workspace |
| the blocks and the tree factorization of M from its pattern, the Euler parameters by the Schur complement, the factors of constant blocks cached (E4), with measurements on TX2, ANYmal, a chain and mass points | the workspace |
