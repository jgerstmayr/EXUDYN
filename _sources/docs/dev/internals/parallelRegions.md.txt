# The parallel regions of the solvers

How the solvers run their loops on several threads (`src/Utilities/Threading.h/.cpp`, `src/Main/CSystem.cpp`). What a
user sets is {ref}`sec-overview-basics-speedup`; the parallel assembly of the Jacobians is
[systemJacobians.md](systemJacobians.md) §3, the user functions on threads [userFunctions.md](userFunctions.md) §3.

The measurements are from a Ryzen 9 9950X (16 cores, 32 logical processors, two dies of 8 cores with an L3 cache
each), Windows, MSVC, Python 3.13, regular module; the models are those of `python/testing/solverBaseline.py`
(GeneralizedAlpha, EigenSparse, modified Newton; RK44 for `contactSpheres`). A time is the smallest of 7 runs.

## 1. The task manager

- `ExuThreading::ParallelFor(n, f, tasks)` runs `f` over `0...n-1` in one **parallel region**,
  `TaskManager::CreateJob`: the main thread publishes the job, clears one flag per worker, takes its own share and
  waits for every worker's flag. The workers spin between regions (`std::this_thread::yield`), so a region starts
  without a wake-up. Without a task manager (one thread) `ParallelFor` is a plain loop.
- **The tasks.** With load balancing (`parallel.useLoadBalancing`, the default) the threads take tasks from an atomic
  counter, `GetTaskSplit` of them: `taskSplitTasksPerThread` (16) per thread from `taskSplitMinItems` (50) items per
  thread on, else one per thread. Without it each thread takes a fixed range.
- **The workers of a computation.** `AcquireWorkers` at the start of a solver and `ReleaseWorkers` at its end, both
  under `poolMutex`; outside a computation `num_threads` is 1, so code there runs serially. The persistent workers of
  `special.solver.multithreading.StartPersistentThreads` (#3437) are a task manager parked between computations and attached to one
  with the same number of threads; a computation with another number starts its own and warns.
- **Exceptions** of a worker are copied under a mutex; the main thread waits for all workers, then rethrows (#3229).
  A region inside a region is not supported (`TaskManager::JobIsRunning()`). The flags are stored `seq_cst` and
  loaded `acquire`, so that a worker sees the job and the main thread the results; `relaxed` crashed on ARM (#3499).
- **Python** is not called in a region: items with Python user functions run in the main thread afterwards (#2978).

## 2. The cost of a region

20 000 regions back to back, one task per thread, each task summing `work` numbers [µs per region]:

| threads | empty | work 100 | work 1000 | work 10 000 | 10 000 serially |
|---:|---:|---:|---:|---:|---:|
| 2 | 0.24 | 0.30 | 0.61 | 3.8 | 7.0 |
| 4 | 0.44 | 0.46 | 0.80 | 4.0 | 14.1 |
| 8 | 0.71-0.90 | 0.74 | 1.08 | 4.5 | 28.8 |
| 16 | 3.0-3.3 | 2.8 | 2.7 | 6.3 | 58.7 |

With 16 threads the threads span both dies. A region pays from about 1000 operations per thread. Starting and stopping
the workers of a solve costs 0.15 ms with 4 threads and 0.7 ms with 16, which the persistent workers save.

## 3. The regions of a solver

| computation | regions |
|---|---|
| implicit residual (GeneralizedAlpha, TrapezoidalIndex2, static solver) | 1: `ComputeResidualPartsParallel` (section 4); the global mass matrix only where M q_tt is not computed per body (section 5) |
| explicit stage | 1: `ComputeResidualPartsParallel` with the objects and the loads; the mass matrix if it is not constant; the update loops of `CSolverExplicit.cpp` from 100 nodes |
| Jacobian | `JacobianODE2RHS`, `JacobianAE`, `ComputeMassMatrix` ([systemJacobians.md](systemJacobians.md) §3) |
| implicit Runge-Kutta stage | one region per part: mass matrix, objects, loads, reaction forces, algebraic equations - several multipliers per step |
| GeneralContact | 5 per evaluation: data and bounding boxes of spheres, of triangles, of ANCF cables; the forces of spheres and of triangles; a region with an empty list starts as well (0.5 µs) |
| post-Newton (`listDiscontinuousIteration`) | one region, in the main thread with a user function |

A part runs in parallel only from its lower limit `parallel.multithreadedLowerLimit...` (section 7). The trace of
rigidBodyJoints50 on 4 threads (section 8): 1623 regions of `ComputeResidualPartsParallel` (13.8 µs each), 105 of
`ComputeMassMatrix` and of `JacobianAE`, 104 of `JacobianODE2RHS`. The starts of five regions, one per part, would
take 11 / 24 / 52 % of a residual of rigidBodySpringDampers50 (20-29 µs) on 4 / 8 / 16 threads.

## 4. One region per residual

`CSystem::ComputeResidualPartsParallel(tempArray, reactionForces, computeAE, velocityLevel)` runs the parts of a
residual that would each run in parallel - the ODE2 objects, the loads, the reaction forces C_q^T lambda (if
`reactionForces != nullptr`), the algebraic equations (if `computeAE`) - as one task list in one region, if at least two
of them qualify (`ParallelObjectsODE2`, `ParallelLoads`, `ParallelReactionForces`, `ParallelAlgebraicEquations`);
otherwise each part runs in its own region. The parts read the same state and write different outputs, no part reads
what another writes; `PreComputeItems()` runs once before the region.

- **Buffers.** Each part writes into its own buffer of the thread's `TemporaryComputationData`: `sparseVector`,
  `sparseVectorLoads`, `sparseVectorReactions`, `sparseVectorAE`. The bodies of the tasks are member functions shared
  with the separate regions: `ComputeODE2ObjectTask`, `ComputeODE2SingleLoad`, `ComputeReactionForcesTask`,
  `ComputeAlgebraicEquationsTask`.
- **Merges.** The functions that merge the parts are unchanged and must follow, in any order:
  `ComputeSystemODE2RHS` (objects, objects with user functions, GeneralContact, then the loads in
  `ComputeODE2LoadsRHS`), `ComputeODE2ProjectedReactionForces` with the same multipliers, `ComputeAlgebraicEquations`
  with the same velocity level. Each finds its flag in `residualParts` set and merges, or runs its own region. The
  callers call `ResetResidualParts()` after the merges, so that no part is left for a later call.
- **Interleaved tasks** (`residualTaskOrder`, rebuilt when a size changes): the parts are interleaved in proportion to
  their sizes, so that each range of tasks holds its share of every part. Contiguous parts gave some threads only the
  cheap tasks: beam3D60 on 4 threads, 60 beams followed by 60 mass-proportional loads, took 104 instead of 77 ms.
- **Objects with several tasks** (#3530): an object gives the loops `CObject::NumberOfTasks()` tasks, by default 1.
  `PreComputeItemLists` builds the task lists `tasksComputeObjectODE2LhsNoUF` (residual and ODE2 Jacobian) and
  `tasksBodyWithODE2CoordsNoUF` (mass matrix), an entry per object, or per task of an object with more than one; the
  lower limits count these tasks, so that one large mesh reaches them. A task of such an object adds its part of the
  left-hand side to the thread's sparse vector (`ComputeODE2LHSTask`, with M q_tt of section 5), appends its part of
  the Jacobian or of the mass matrix as triplets in global indices (`ComputeJacobianODE2Task`,
  `ComputeMassMatrixTask`); the inverse mass matrix is computed by the first task for the whole object. The object
  needs its own ODE2 Jacobian and none by ODE1 coordinates. Serially, and below the lower limits, the system calls the
  functions of the whole object.
- **Not in the region**: the mass matrix (ObjectFFRF, ObjectKinematicTree and ObjectGenericODE2 use the same mutable
  scratch members in their mass matrix and their ODE2 left-hand side, so the two may not run concurrently on one
  object; section 5 moves M q_tt into the object's task instead), GeneralContact (its phases depend on each other, and
  with many contacts their work outweighs the starts), the implicit Runge-Kutta solvers, the update loops of the
  explicit stage (they depend on the stage), the Jacobians.
- **Results.** Without load balancing 4 threads give bitwise the result of one thread (`parallelResidualTest.py`).
  With load balancing the order of summation depends on the scheduling, in one region as in separate ones, and with
  it the Newton iterations: the chain of 30 bricks on joints differs by up to 5e-6 between runs.
- **Timers.** `ODE2RHS` includes the common region; `reactionForces` and `AERHS` measure their merges and their
  serial items only. On one thread every timer measures its own part.

## 5. M q_tt per body

When the mass matrix is not constant, the implicit residual does not build the global mass matrix (#3500):
`CSolverImplicitSecondOrder` sets `CSystem::massTimesAccelerationInLHS` around its residual, and the task of each body
adds M_b q_tt,b to its ODE2 left-hand side (`CSystem::AddMassTimesAcceleration`); the residual is minus the right-hand
side. `CObjectBody::AddMassTimesAcceleration` computes the product without forming the matrix for ObjectMassPoint and
ObjectRigidBody (the blocks of `ComputeMassMatrix`, the center of mass included); every other body falls back to its
local mass matrix, dense, or as triplets with the global indices mapped to the local rows. This needs every body in
the list of ODE2 objects (`MassTimesAccelerationPerBodyAvailable`); otherwise the residual builds the global mass
matrix in a region of its own. The Jacobian computes the mass matrix itself.

- The order of summation differs from the global product: about 30 test model references moved by 1e-14 to 1e-9, the
  contact models journalBearingTest (1e-5) and contactPrimitivesTableTest (4e-4) more.
- rigidBodySpringDampers50 on one thread: 71.6 ms with the generic product (95 000 mass matrices formed and
  multiplied), 64.4 ms with the direct product of the rigid body. The global mass matrix took 76 of 204 ms of beam3D60.

## 6. The placement and the waiting of the threads

A worker spinning on the second logical processor of the main thread's core slows the main thread by up to 50 % - the
factorization, the Newton update, the merges, the user functions -, depending on where the operating system puts the
threads; the same run gave 70 or 105 ms. Two remedies in `Threading.cpp` (#3494):

- **Placement** (`special.solver.multithreading.pinThreadsToCores`, True): `AcquireWorkers` pins the main thread to the physical
  core it is on and orders the other cores - those sharing its L3 cache first, then the rest; worker `i` takes core
  `i` at its next task (`pinGeneration`); `ReleaseWorkers` restores the main thread's affinity. The topology is read
  once per process: Windows `GetLogicalProcessorInformationEx`, processor group 0 and the process affinity; Linux
  sysfs `topology/` and `cache/index3/id` of the allowed processors. No placement on macOS (Apple silicon has no SMT)
  nor with more threads than cores. Several processes with threads at the same time are placed on the same cores;
  then `pinThreadsToCores = False`.
- **Waiting** (`special.solver.multithreading.workersIdleSpinTime`, 1 ms; < 0: never sleep): a worker without a task for that time
  sleeps on the condition variable; `CreateJob` wakes it if `sleepingWorkers` > 0. The worker counts itself before it
  checks its flag again, both `seq_cst`, so no wake-up is lost. A pause instruction in the spin instead of `yield` did
  not help (100-10 000 pauses per yield, medians unchanged): any running thread on the sibling logical processor takes
  half the core. `parallel.suspendWorkersDuringFactorization` (#3428) lets them sleep during a factorization.

[ms], all regions / every lower limit at 1e9 (the workers run, no region starts):

| model | threads | pinThreadsToCores False, never sleep | defaults |
|---|---:|---:|---:|
| rigidBodySpringDampers50 (1 thread: 68) | 8 | 32.9 / 72.8-84.4 | 32.0 / 69.3 |
| rigidBodyJoints50 (1 thread: 89) | 4 | 89.1 / 107.6 | 66.4 / 89.0 |
| | 8 | 76.2-84.6 / 93-112 | 57.5 / 89.5 |
| beam3D60 (1 thread: 218) | 4 | 109.6 / 222.9 | 77.5 / 217.6 |
| | 8 | 75.9-81.2 / 221-250 | 55.7 / 217.8 |
| contactSpheres, RK44 (1 thread: 219) | 8 | 93-136 | 80.4 |

With the defaults the times are the same from run to run, otherwise up to 40 % apart. 16 threads remain slower than 8
on this machine, as they span both dies.

## 7. The serial threshold

A solver starts no workers if no parallel loop may run (`CSystem::HasParallelWork`: a list reaching its lower limit,
a GeneralContact, 100 nodes for the loops of the explicit solvers, or the threads used by the linear solver -
PardisoMKL, `parallelSubstitution`); it then runs serially and says so at `verboseMode` 1 (massOscillator on 4
threads 0.37 ms, as on one).

Chains with every lower limit at 1, per step, the ratio to one thread:

| model | n | 1 thread [µs/step] | 2 | 4 | 8 threads |
|---|---:|---:|---:|---:|---:|
| mass points on springs | 5 | 6.1 | 1.16 | 1.05 | 1.09 |
| | 10 | 11.8 | 0.88 | 0.73 | 0.72 |
| | 50 | 56.0 | 0.71 | 0.45 | 0.39 |
| rigid bodies on spring-dampers | 5 | 23.2 | 0.90 | 0.75 | 0.76 |
| | 50 | 210.2 | 0.75 | 0.50 | 0.37 |
| rigid bodies on revolute joints | 5 | 26.2 | 0.96 | 0.76 | 0.77 |
| | 50 | 249.6 | 0.85 | 0.62 | 0.52 |

Threads pay from about 10 objects with some work each; 10 cheap ones still lose 5-16 %. So
`parallel.multithreadedLowerLimitResiduals` is 10; the limits of loads, Jacobians and mass matrices stay at 20, as their
lists follow the objects. The limits count items, not their cost.

**The state measured** [ms]:

| model | 1 thread | 4 threads | 8 threads | 16 threads |
|---|---:|---:|---:|---:|
| rigidBodySpringDampers50 | 64.4 | 35.3 | 27.0 | 36.8 |
| rigidBodyJoints50 | 78 | 56 | 48 | 57 |
| beam3D60 | 204 | 71.3 | 48.6 | 45 |
| contactSpheres, RK44 | 213 | 94 | 72-75 | 124-134 |

The times on threads are with the generic product of section 5; the performance models are in the manual's table of
releases.

## 8. How to measure

- **Conditions.** The smallest of 7 runs on an idle machine, with the placement of section 6.
- **The solver timers** (`simulationSettings.displayComputationTime`) give the main parts; on threads `ODE2RHS`
  contains the common region of section 4.
- **The trace** (#3501): `Threading.cpp` has a compile switch `EXUDYN_TRACE_PARALLEL` (a commented `#define` next to
  `PRINTDEBUGINFORMATION`, off in the released modules). Built with it, each computation that releases its threads
  prints to stderr, per call site of `ParallelFor`, the number of regions and their total and mean time; with the
  environment variable `EXUDYN_PARALLEL_TRACE=<file>`, every task is appended to the file as
  `region,site,thread,task,start_us,end_us`, the times since the first region of the computation - one bar per task
  and thread, as in a Paje trace. The site is the function that calls `ParallelFor` (from the type name of its lambda
  with MSVC; the mangled name with gcc). Up to 2 million tasks are kept; the cost is two clock readings per task.

Reading a trace - the duration of the regions per site and the share of a region the threads wait:

```python
import pandas as pd
t = pd.read_csv('trace.csv', names=['region', 'site', 'thread', 'task', 'start', 'end'])
r = t.groupby('region').agg(site=('site', 'first'), start=('start', 'min'), end=('end', 'max'))
busy = t.assign(work=t.end - t.start).groupby(['region', 'thread']).work.sum().unstack()
print((r.end - r.start).groupby(r.site).describe())       #duration of the regions per site [us]
print(1 - busy.mean(axis=1) / (r.end - r.start))          #share of a region the threads wait, per region
```

The tests are in `python/TestModels`: `parallelResidualTest.py` (1 and 4 threads agree, bitwise without load
balancing), `threadPlacementTest.py` (the same result for each placement and waiting), `persistentThreadsTest.py`.
