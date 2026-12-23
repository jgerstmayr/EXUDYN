# The sparse linear solvers inside

How the sparse linear solver of the implicit and static solvers factorizes and solves the Newton Jacobian: Eigen's
`SparseLU` with the substitution by rows, Intel MKL PARDISO loaded at run time, the parallel substitution with a
nested-dissection ordering, and what the threads do during a factorization. Which solver a user chooses is in the
user manual, {ref}`sec-overview-basics-speedup`; how the Jacobian is assembled is [systemJacobians.md](systemJacobians.md),
the Newton loop that calls the solver [solvers.md](solvers.md).

## 1. Files, classes and settings

| file | what |
|---|---|
| `src/Linalg/LinearSolver.h/.cpp` | `GeneralMatrixEigenSparse`: triplets, `setFromTriplets`, `FactorizeNew`, `Solve`; the choice between the solvers below, the PARDISO check and fallback |
| `src/Linalg/ParallelSubstitution.h/.cpp` | `SparseLURows<Ordering>` (SparseLU with its factors copied into rows), `NestedDissection`, `NestedDissectionOrdering`, `SparseLUParallel` |
| `src/Linalg/PardisoMKL.h/.cpp` | `PardisoLibrary` (loading `mkl_rt`, the MKL thread), `PardisoSolver` (one PARDISO handle; the matrix types 11, 2, -2) |
| `src/Pymodules/PyPardisoFactorization.h`, `python/exudyn/solver.py` | `exudyn.solver.SparseFactorization` on the private `_PardisoFactorization`: one matrix factorized by PARDISO for Python, used by `exudyn.FEM` (`backend='pardiso'`, `FEM/linearAlgebra.py`) |
| `src/Solver/CSolver.cpp` | `SolverLocalData::SetLinearSolverType`: `UsePardiso` for the Jacobian, the mass matrix and the AE Jacobian |
| `src/Solver/CSolverBase.cpp` | the structural groups for the parallel substitution, `AcquireWorkers` / `ReleaseWorkers` |
| `src/Utilities/Threading.h/.cpp` | `TaskManager::SuspendWorkers`, `ResumeWorkers`, the persistent workers |
| `src/Main/Experimental.h` | the settings of `exudyn.special.solver.multithreading` |
| `definitions/structureDefsSimulationSettings.py` | `linearSolver`, `linearSolver.eigenSparse`, `linearSolver.pardiso`, `parallel`; the sparse matrices read them through `SetSparseSolverSettings` at each factorization and solve, so a change during a simulation acts |

`FactorizeNew` of `GeneralMatrixEigenSparse` takes the first that applies:

```
PardisoActive() (PardisoMKL, not fallen back, not symmetric)  ->  PardisoSolver::Factorize; failed: fallback, SparseLU
linearSolver.eigenSparse.parallelSubstitution, not symm.      ->  SparseLUParallel; failed: SparseLU
not symmetric                                                 ->  SparseLURows<COLAMDOrdering>, ExtractRows if solveByRows
symmetric (EigenSparseSymmetric)                              ->  SimplicialLDLT
```

| setting | default | what |
|---|---|---|
| `linearSolver.solverType` | `EXUdense` | `EigenSparse`, `PardisoMKL` (experimental), `EigenSparseSymmetric`; `PardisoMKL` assembles as `EigenSparse` |
| `linearSolver.reuseAnalyzedPattern` | True | SparseLU keeps its analysis (COLAMD ordering, elimination tree) while the index arrays of the matrix are the same; the factors are those of a new analysis |
| `linearSolver.dropThreshold` | 0 | entries left out relative to the largest of their row and column (#3448) |
| `linearSolver.eigenSparse.solveByRows` | True | the substitution by rows (section 4.1) |
| `linearSolver.eigenSparse.parallelSubstitution` | False | experimental: nested dissection and the substitution on the threads (section 4.2) |
| `linearSolver.eigenSparse.parallelSubstitutionPivotThreshold` | 1e-6 | diagonal pivot threshold of that factorization |
| `linearSolver.numberOfThreads` | 0 | threads of MKL; 0: those of the TaskManager |
| `linearSolver.residualCheckPeriod` | 1 | the residual is checked after every n-th factorization of an analysis, the first always; 0: never |
| `linearSolver.residualTolerance` | 1e-6 | relative residual above which the solve is refined, then the matrix falls back to SparseLU |
| `linearSolver.refinementSteps` | 3 | steps of iterative refinement on the factorization before a fallback |
| `linearSolver.pardiso.maximumFallbacks` | 10 | matrices that may fall back to SparseLU before the simulation stays with SparseLU |
| `linearSolver.pardiso.fallback` | True | False: an error instead of the fallback |
| `linearSolver.pardiso.parameters` | `{}` | expert: `{index: value}` written into `iparm` after Exudyn's defaults |
| `parallel.suspendWorkersDuringFactorization` | False | the workers sleep during a factorization of at least `suspendWorkersMinimumSize` (1000) unknowns |

The four general settings of `linearSolver` are read only by PardisoMKL so far; their names leave them open for the
other sparse solvers.

The counters of one simulation, per system matrix (`LinearSolverStatistics` of `GeneralMatrix`, reset by
`SetLinearSolverType`), are returned by `solver.GetLinearSolverInfo()` as a dict; the mass matrix under `massMatrix`
where it was factorized (#3542).

Tests in `python/TestModels`:
`pardisoSolverTest.py`, `parallelSubstitutionTest.py`, `persistentThreadsTest.py`.

## 2. Where the time is

Shares of the solver time, per call in brackets; chains of rigid bodies on revolute joints and on RigidBodySpringDamper;
`EigenSparse` before the substitution by rows, generalized-alpha, 100 steps, Exudyn
1.13.560:

| model | n | Newton | factorizations | solves | Jacobian | residual |
|---|---:|---|---:|---:|---:|---:|
| revolute chain | 100 | modified | 14: 9 % (403 us) | 523: 19 % (22 us) | 3 % | 28 % |
| revolute chain | 100 | full | 199: 59 % (341 us) | 199: 4 % (23 us) | 19 % | 7 % |
| revolute chain | 1000 | modified | 31: 20 % (4.7 ms) | 491: 16 % (244 us) | 5 % | 24 % |
| revolute chain | 1000 | full | 227: 64 % (4.6 ms) | 227: 4 % (286 us) | 16 % | 6 % |
| spring chain | 1000 | modified | 1: 1 % (2.4 ms) | 266: 13 % (149 us) | 3 % | 64 % |
| spring chain | 1000 | full | 198: 34 % (6.3 ms) | 198: 1 % (240 us) | 58 % | 5 % |

With modified Newton (the default) the solves cost as much as the factorizations or more; with full Newton the
factorization dominates. **The Jacobians carry numerical noise**: entries below 1e-14 of their row's maximum are 46 %
of the revolute chain of 1000 bodies and 67 % of the spring chain - rotation terms that are zero up to round-off. They
cost fill-in and they come and go between Jacobians, as exact zeros are not stored, so **the pattern changes from one
Jacobian to the next**; every analysis-reusing scheme below has to live with it. Condition numbers (1-norm estimate):
revolute chain 4e3 / 2e7 / 2e11 for 10 / 100 / 1000 bodies, spring chain of 1000 bodies 9e2.

## 3. MKL PARDISO, loaded at run time (#3431)

- **No MKL at build time and none in the wheel** (rule 6 of CLAUDE.md): the user installs it (`pip install mkl`, conda);
  `PardisoLibrary::Load` loads `mkl_rt` once per process under a mutex - `LoadLibraryExW` with
  `LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR` on Windows, so that `mkl_core`, the threading layer and `libiomp5md` are found next
  to it; `dlopen(RTLD_NOW | RTLD_LOCAL)` on Linux and macOS (setup.py links `-ldl`). Search order: `EXUDYN_MKL_LIBRARY`
  (a full path), `sys.prefix` and `sys.base_prefix` (`Library/bin/mkl_rt.2.dll`, `lib/libmkl_rt.so.2`), the system
  search path. `pardisoinit`, `pardiso`, `MKL_Set_Num_Threads` and `MKL_Get_Version_String` are taken by name with the
  C signatures of the LP64 interface (Exudyn's sparse indices are `int`); no MKL header. Eigen's `PardisoSupport` is not
  used: it includes `mkl.h` and links `mkl_rt`. Without MKL, selecting the type raises a `ValueError` that says how to
  install it. `exu.special.solver.PardisoInfo()` returns `{'available', 'library', 'version', 'message'}`.
- **Every call of MKL runs on a thread of its own** (`PardisoLibrary::RunOnThread`, a persistent thread, the caller
  waits). Called on the solver's thread, PARDISO of MKL 2025.0 on Windows changed values the caller kept in registers:
  Newton lost its initial residual (75 instead of 40 iterations on 10 mass points, 1103 instead of 198 on 1000 bodies)
  while each solve had a residual of 1e-16; the sequential threading layer did the same, the TBB layer did not.
- **The matrix**: Eigen's compressed columns are the compressed rows of the transposed, so PARDISO solves with the
  transposed (`iparm[11] = 2`), zero-based (`iparm[34] = 1`), `mtype = 11`, without a copy.
- **The analyzed pattern is the union of the patterns seen** (section 2): a matrix within it is factorized with zeros
  in its missing entries, one outside it is analyzed again with the union (66 analyses in the first 100 steps of the
  spring chain). Phases: 11 when the pattern grows, 22 in `FactorizeNew`, 33 in `Solve` (on a copy of the right-hand
  side, which may be the solution vector), -1 with the matrix.
- **The check**: after the first factorization of an analysis and every `checkPeriod`-th one, the solve is
  followed by $\lVert A x - b\rVert / \lVert b\rVert$ with Eigen's matrix. Above `residualTolerance` the solve is
  refined on the factorization, up to `refinementSteps` times: $r = b - A x$, $A\,\Delta x = r$, $x \mathrel{+}= \Delta x$
  (#3538). Still above it, NaN or an error code: this matrix is factorized and solved with SparseLU, the next one with
  PARDISO again; a warning names the cause at the first fallback, and after `maximumFallbacks` of them the
  simulation stays with SparseLU until the solver is initialized again.
- **Perturbed pivots** (#3538): the Newton Jacobians of a TET10 mesh with time steps where mass and stiffness are of
  similar size (solidFEMCantilever.py, 61347 coordinates, $h$ = 2 ms) get 1-2 perturbed pivots and a residual of 7e-5,
  the matrices with smaller or larger steps none. Two steps of MKL's refinement leave it at 7e-5; one step of the
  refinement above gives a factor of about 50 (1.4e-6, 2.7e-8, 5.3e-10), a matrix with 2 perturbed pivots stays at
  2.5e-5 and falls back. `iparm[7] = 10` refines every solve and reaches 1e-11 on the first, but not the second. The
  hand-over as compressed rows gives the same residuals (as below).
- **The refinement of PARDISO, `iparm[7]`** (#4003): 2 after a factorization with perturbed pivots (`iparm[13] > 0`),
  0 otherwise, set after each factorization unless `pardiso.parameters` gives it. `pardisoinit` sets 2, with which MKL
  refines every solve twice, perturbed pivots or not; with 0, MKL 2025.1 refines no solve, also not after perturbed
  pivots (`iparm[6]` = 0), against its documentation. Two steps cost two solves and a product with the matrix: a
  solve took 2-4 times as long (8 threads; per solve 147 / 73 us on a revolute chain of 100 bodies, 1.4 / 0.57 ms on
  one of 1000 bodies, 21 / 7.9 ms on the static Tet10 cantilever of 19,926 coordinates, 97-130 / 40-53 ms on the
  dynamic one of 61,854, 130-145 / 32-36 ms with $h$ = 0.5 ms); the results changed by round-off (1e-13), the
  Newton iterations not at all, as no Jacobian of these models had perturbed pivots. Where they appear - the revolute
  chain without the scaling and matching, `iparm[10] = iparm[12] = 0`, 30 perturbed pivots - the two steps keep the
  residual of the checks at 2e-5; without them it is 8e-3, and modified Newton needs a few more iterations.
- **The defaults `iparm[1] = 0` (minimum degree) and `iparm[23] = 0` (one-level factorization)**, from a study of 18
  exported Jacobians (ODE models, index-3 and index-2 chains of 10-1000 bodies, pendulums, four-bar loops), each solved
  in its own process, tolerance 1e-8 (#3430):

| hypothesis | result |
|---|---|
| the hand-over (transposed CSC) | refuted: the same residuals as compressed rows |
| scaling | refuted: equilibration did not help; PARDISO's scaling and matching off was worse (13 of 18 failed) |
| conditioning | the limit, not the cause: every working solver, SuperLU included, has 3e-11 at 2e7 and 1e-7 at 2e11 |
| numerical noise | refuted: dropping entries below 1e-14 changed nothing that failed |
| zero diagonal of the multipliers | refuted: the weighted matching moves large entries to the diagonal; index 2 as index 3 |
| the settings | **the cause**: METIS (`iparm[1] = 2`, MKL's default) with the parallel or two-level factorization failed on 12 of 18 on 8 threads, with error -15, NaN or an access violation on 1000 bodies; minimum degree with the one-level factorization solved all 18 on 1, 8 and 16 threads to the residual of SuperLU |

  METIS with the two-level factorization would be another 3-5 times faster where it works; `pardiso.parameters` keeps
  it reachable, guarded by the check. Hence the default tolerance 1e-6: the wrong solves had 1e-2 and more.
- **`exudyn.solver.SparseFactorization`** (#3998) factorizes one matrix for Python, for the static modes and the
  shift-invert eigensolves of `exudyn.FEM` - symmetric matrices of meshes, not Jacobians: type 2 (Cholesky) for
  `Kii`, $K + U U^T$ of the saddle-point solve and $K - \sigma M$ with $\sigma < 0$, the shift of the free mesh;
  type -2 (Bunch-Kaufman) for a shift between eigenvalues, which gives the inertia in `iparm[21]`, `iparm[22]`;
  type 11 for unsymmetric matrices. On top of the defaults above, which include the refinement only after perturbed
  pivots (0.015 instead of 0.045 s per solve at 53k coordinates; residual 1e-12 instead of 3e-13): the ordering of
  METIS (`iparm[1] = 2`). `Solve` takes many right-hand sides in one call of phase 33. Python
  passes the lower triangle in compressed columns, which are the rows of the upper triangle that PARDISO takes, so
  `iparm[11]` is 0 for the symmetric types; no residual check, as these matrices are factorized without perturbed
  pivots. The solvers of Exudyn keep type 11 and minimum degree. Tet10 block 2 x 1 x 1 clamped at one end
  (`tools/benchmarks/femFactorizationTiming.py`, the machine of FEMredesign.md L8, 16 cores), seconds for 52,920 /
  209,088 / 465,948 free coordinates:

  | solver | factorization | 12 solves | eigensolve (20 modes, 100 solves) | peak memory |
  |---|---|---|---|---|
  | SuperLU, minimum degree of $A^T + A$ (`backend='native'`) | 21.7 / 360 / - | 1.5 / 7.5 / - | 37.5 / 410 / - | 1.6 / 10.4 GB / - |
  | PARDISO, `SparseFactorization`, type 2, METIS (`'pardiso'`) | 0.67 / 6.4 / 28.4 | 0.035 / 0.36 / 1.8 | 2.6 / 18.1 / 61.2 | 1.4 / 5.3 / 11.1 GB |

  The SuperLU case of 209k ran beside a build of Exudyn. With the free mesh of 53k, `ComputeEigenmodes` (10 modes) takes
  22.8 / 2.5 s with scipy / PARDISO, `ComputeHurtyCraigBamptonModes` with two RBE2 interfaces 16.2 / 2.0 s, with two
  RBE3 interfaces 50.8 / 3.2 s; with PARDISO at 212k 19.9, 15.9 and 21.2 s. The eigensolve is then the larger part:
  100 single solves, which ARPACK asks one after the other.
- **What it gains** (Exudyn 1.13.563, 100 steps, wall time, CPU time on 8 threads in brackets):

| model | Newton | EigenSparse 1 thread | EigenSparse 8 | PardisoMKL 1 thread | PardisoMKL 8 |
|---|---|---:|---:|---:|---:|
| spring chain 1000 | full | 3.50 s | 2.14 s (17 s) | 3.73 s | 2.15 s (32 s) |
| spring chain 1000 | modified | 0.31 s | 0.16 s | 0.46 s | 0.29 s |
| revolute chain 1000 | full | 1.59 s | 1.52 s (12 s) | 1.59 s | 1.12 s (17 s) |
| revolute chain 1000 | modified | 0.77 s | 0.55 s | 1.12 s | 0.90 s |

  Over 1000 steps of full Newton, once the union pattern has settled: spring chain 36.9 / 18.5 s with EigenSparse on
  1 / 8 threads (sleeping workers), 34.2 / 15.3 s with PardisoMKL; revolute chain 21.7 / 18.6 and 21.9 / 16.8 s. The
  factorization is 1.5-5 times faster than Eigen's, the solve 2-4 times slower, and the growing union pattern costs
  analyses: **PardisoMKL pays only for full Newton on large systems with several threads, and stays experimental.**

## 4. The substitution

### 4.1 By rows, the default (#3441)

`SparseLURows<Ordering>` is Eigen's `SparseLU` whose `factorize` invalidates the rows and whose `ExtractRows()` copies
the supernodal L and the U into compressed rows after a successful factorization; `SolveRows` is the serial forward and
backward substitution with them. Eigen's supernodal solve is slow for the small supernodes of multibody systems. With
`EigenSparse` (COLAMD): the 5 performance models 22.21 -> 21.68 s (perf3DRigidBodies -18 %), 52 test models with
sparse solvers 21.23 -> 20.64 s (up to -11 %), none clearly slower; on the chains of section 4.2 the solve alone is
1.6-2.8 times faster.

### 4.2 In parallel, by nested dissection (#3432, experimental)

The triangular solves of SparseLU with COLAMD have about 3 unknowns per level on chains (revolute chain of 1000 bodies:
3563 / 3997 levels of L / U for 13000 unknowns), so a level-scheduled solve gains nothing. A nested-dissection ordering
makes the two halves below each separator independent; on the symbolic factors of $A + A^T$ it cut the levels of the
chains from 1000-4500 to 40-100 at about twice the fill, a speedup bound of 18-60.

- `SparseLUParallel` is `SparseLURows<NestedDissectionOrdering>`: nested dissection by breadth-first level separators
  (no METIS) to a depth of about two subtrees per thread; after each factorization the rows are checked against the tree
  and scheduled by depth - the forward substitution from the leaves up, the backward one from the root down, the nodes
  of one depth in a `ParallelFor`, a depth with less than 2000 nonzeros serially.
- **Row pivoting couples subtrees**: unknowns with a zero diagonal (the multipliers, the first Euler parameters at the
  reference rotation) are **lifted into the highest tree node of their neighbours with a nonzero diagonal** and ordered
  last in it - only the nodes of the dissection decide, lifting along lifted neighbours carried a whole chain into the
  root -, and the pivot threshold is lowered to `parallelSubstitutionPivotThreshold` (1e-6). The threshold compares
  unscaled entries: with 1e-3 the slopes of an ANCF cable of 1500 elements, whose diagonal is about the element length
  times the entries of the positions, pivoted off the diagonal in 455 of 464 factorizations, each then solved serially
  and ordered anew (4.3 instead of 1.4 s); a symmetric scaling $S A S$, $S = \mathrm{diag}(1/\sqrt{|a_{ii}|})$, removed
  that, but made the factors of chains of rigid bodies with Euler parameters 20 % slower.
- **The pattern changes** (section 2): an ordering of the pattern seen was crossed by new entries in 77 of 80
  factorizations. The solver passes the coordinates of each object (`GeneralMatrix::SetStructuralGroups`, from the
  local-to-global indices of ODE2, ODE1 and AE), and the ordering works on the union pattern joined with their cliques;
  it is kept while every entry joins related tree nodes, and only Eigen's analysis is renewed. Keeping the zeros in the
  Jacobian instead made the factorization 1.8 times slower.
- A factor that still couples two subtrees is solved serially by rows and ordered anew next time; a failed
  factorization goes to SparseLU. Both count in `parallelSubstitutionSerial` of the solver statistics.

Measured (best of three, seconds: total (factorization, solve); the results agree to 1e-9):

| model | Newton | SparseLU 8 threads | ND 1 thread | ND 8 threads |
|---|---|---|---|---|
| revolute chain 100 | modified | 0.464 (0.152, 0.114) | 0.675 (0.156, 0.041) | 0.568 (0.254, 0.044) |
| revolute chain 1000 | modified | 0.973 (0.406, 0.262) | 1.538 (0.357, 0.102) | 0.852 (0.434, 0.059) |
| revolute chain 1000 | full | 2.888 (2.399, 0.142) | 3.495 (2.100, 0.055) | 3.156 (2.783, 0.031) |
| mass point chain 1000 | modified | 0.537 (0.001, 0.095) | 1.591 (0.000, 0.055) | 0.468 (0.001, 0.053) |
| mass point chain 10000 | full | 0.967 (0.580, 0.032) | 1.947 (0.478, 0.015) | 0.832 (0.531, 0.011) |

The threads add a factor 0.9-1.7 on top of the rows (a solve takes 10-60 us); the factorization with the ordering is as
fast as with COLAMD on one thread, but 7-70 % slower on 8. In total: modified Newton on chains of 1000 and more 9-13 %
faster, small systems and full Newton slower; so it stays off.

## 5. The threads during a factorization (#3428, #3437)

Eigen's factorization is serial, and MKL's threads are its own (OpenMP or TBB). `SuspendWorkersDuringFactorization`
in `FactorizeNew` calls `TaskManager::SuspendWorkers()` for a factorization of at least `suspendWorkersMinimumSize`
unknowns: a waiting worker then sleeps on a condition variable until `ResumeWorkers()`, the next job (`CreateJob`
resumes first) or the end of the TaskManager - exactly as long as the factorization. Full Newton, 8 threads,
EigenSparse: spring chain 2.14 s (CPU 17 s) -> 1.89 s (CPU 6.9 s), revolute chain of 1000 bodies 1.52 s (12 s) -> 1.31 s
(4.3 s); modified Newton within the scatter. Off by default: very small parallel tasks pay the wake-up.

`exu.special.solver.multithreading.StartPersistentThreads(n)` keeps workers between simulations; `AcquireWorkers` gives them to a
solver whose `parallel.numberOfThreads` is `n` and otherwise starts a task manager of its own for that run;
`ReleaseWorkers` parks them again, by a ticket that leaves alone threads another computation took over. It saves
0.2-0.8 ms per solver run (a chain of 200 mass points, one step: 0.63 ms with threads of its own on 8 threads,
0.24 ms persistent).

## 6. Decisions

| decision | why |
|---|---|
| MKL loaded at run time, LP64, no header, no `PardisoSupport` | numpy stays the only mandatory dependency; nothing at build time |
| every MKL call on its own thread | MKL 2025.0 corrupted the caller's registers on Windows (section 3) |
| PARDISO on the union pattern | exact zeros come and go; a new analysis per pattern costs more than the zeros |
| minimum degree, one-level factorization | the only setting reliable on all 18 Jacobians (#3430) |
| METIS and the symmetric types in `SparseFactorization` | the matrices of meshes are symmetric and positive definite or shifted; METIS factorized the Tet10 meshes 2-4 times faster than minimum degree, the symmetric type 2 another 4 times (#3998) |
| PARDISO's refinement (`iparm[7]`) only after perturbed pivots | two steps in every solve made a solve 2-4 times slower and changed the results by round-off only (#3998, #4003) |
| residual check with a fallback to SparseLU | a wrong solve must not reach Newton unnoticed |
| `PardisoMKL` and `parallelSubstitution` experimental | they pay only for some models (sections 3, 4.2) |
| substitution by rows on by default | faster for every model measured (#3441) |
| `reuseAnalyzedPattern` on by default, kept while the pattern is identical | the analysis depends on the pattern only, so the results are the same to the bit; the factorization timer of the sparse test models 16 % shorter, the total 2 % (at most 13 %); a changed pattern costs one compare of the index arrays (#3855) |
| no factorization of independent subsystems in the linear solver | realistic models are coupled; independent systems are systems of one SystemContainer, solved in parallel (#3433) |
