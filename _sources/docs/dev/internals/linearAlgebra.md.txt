# Linear algebra

How the vectors, matrices and their products in `src/Linalg` are built, what they cost, and the rules a change has to
keep: the classes, the fixed sizes, the kernels of `EXUmath`, the transposed view instead of expression templates, the
benchmark that every build carries, its measurements and the decisions taken. The system matrices and the solvers that
use them are {doc}`solvers` and {doc}`systemJacobians`.

## 1. What costs time: small sizes

The linear algebra that costs time is that of small sizes: the local residuals and Jacobians of objects, markers and
connectors, evaluated per item and per step. Long vectors occur in the time integration only (`ResizableVectorParallel`,
the system vectors), dense matrix times vector in the dense solver only. In a chain of 1000 rigid bodies on
`RigidBodySpringDamper` (`perfLargeMassSpringChain`), `ODE2RHS` is 80-85 % of the solver time, and it divides (#3455):

| part of `ODE2RHS` | share |
|---|---:|
| connector: the force (`ComputeConnectorForceRigid`: `Matrix3D` products, `RotationMatrix2RotXYZ`, two 6x6 times vector) | 41 % |
| connector: the kinematics of both markers (rotation matrix and G of the node) | 26 % |
| bodies (`CObjectRigidBody::ComputeODE2LHS`: G, the quadratic velocity term) | 19 % |
| connector: the projection of force and torque by the markers (`MultMatrixTransposedVectorAdd`) | 9 % |
| adding the local vectors into the system vector | 5 % |

All connectors of the performance models go through the connector interface (#2745); the path through `MarkerData` and
its `ResizableMatrix` Jacobians is not taken by any of them. So 70-75 % of `ODE2RHS` are 3x3, 3x4 and 6x6 kernels.

## 2. The classes

| class | file | storage | size |
|---|---|---|---|
| `VectorBase<T>` = `Vector` | `Vector.h` | heap | run time; virtual `SetNumberOfItems`, `AllocateMemory` |
| `ResizableVectorBase<T>` = `ResizableVector` | `ResizableVector.h` | heap, keeps its memory when it shrinks | run time |
| `ResizableVectorParallel` | `ResizableVectorParallel.h` | heap | run time; `+=`, `MultAdd`, `CopyFrom` threaded from `ResizableVectorParallelThreadingLimit` (20000, `BasicDefinitions.h`) on |
| `LinkedDataVector`, `LinkedDataMatrix` | `LinkedData*.h` | a view of other data; no copy (#3302) | run time |
| `ConstSizeVectorBase<T, dataSize>` | `ConstSizeVector.h` | stack, `dataSize` is the **capacity** | run time, up to `dataSize` |
| `SlimVectorBase<T, dataSize>`: `Vector3D`, `Vector6D`, ... | `SlimVector.h` | stack | compile time |
| `MatrixBase<T>` = `Matrix`, `ResizableMatrix` | `Matrix.h`, `ResizableMatrix.h` | heap | run time |
| `ConstSizeMatrixBase<T, dataSize>` | `ConstSizeMatrix.h` | stack, `dataSize` is the capacity | run time rows and columns; default-constructed 0x0 |
| `SlimMatrixBase<T, rows, columns>` = `SlimMatrix<rows, columns>` | `SlimMatrix.h` | stack, `T data[rows*columns]` only | compile time |

All matrices are row-major. The typedefs are in `BasicLinalg.h`:

| typedef | type |
|---|---|
| `Matrix3D`, `Matrix3DBase<T>` (any number type, e.g. `AutoDiff` in the connectors) | `SlimMatrix<3, 3>`, `SlimMatrixBase<T, 3, 3>` (#3459, #3467) |
| `Matrix6D` | `SlimMatrix<6, 6>` (#3458) |
| `Matrix2D`, `Matrix4D`, `Matrix2DF`, `Matrix3DF`, `Matrix4DF` | `ConstSizeMatrix` of 4, 16, 9 values; the float ones serve the graphics (`RTMatrix3D` alike) |

`ConstSizeMatrix` stays where the size is fixed per class but chosen at run time: the G matrices of the rigid-body nodes
(3x3 or 3x4, `ConstSizeMatrix<maxRotationCoordinates * 3>`, returned by the virtual `CNodeRigidBody::GetG`), and the
local matrices of beams and ANCF elements. The marker Jacobians and the local Jacobians of the connectors are
`ResizableMatrix` (3 x n, n = 6, 7, 12, 24 by the bodies).

### SlimMatrix

`NumberOfRows()` and `NumberOfColumns()` are `static constexpr`, so the `EXUmath` kernels (section 3) take a
`SlimMatrix` as argument and as result (`SetNumberOfRowsAndColumns` only checks), and an inlined call sees constant trip
counts. It has the operators `+ - += -= *= /=`, scalar products, the matrix product of any fitting sizes, matrix times
`SlimVectorBase` (also of `AutoDiff`), `v * A` (= A^T v), `MultTransposedMatrix` and `MultTransposedVector` without
forming the transposed, `GetTransposed`, `Trace`, `GetDeterminant`, `GetInverse` (explicit up to 3x3, Gaussian
elimination above), `SetSkewMatrix`, `SetWithDiadicProduct`, `SetSubmatrix`, the conversions to and from
`std::array<std::array<T, columns>, rows>`, `ToPython`/`FromPython` (`PyConversion.h`) and `ToNumPy`.
`SlimMatrixBase(bool)` leaves the data uninitialized, as `Matrix3D(false)` is used.

It converts implicitly from and to `ConstSizeMatrixBase<T, rows*columns>` (the shape checked in the regular module), and
only **explicitly** from a `ConstSizeMatrix` of larger capacity: implicit, it made the overloads of `MultMatrixVector`
for a G matrix (`ConstSizeMatrix<12>`) and `Matrix3D` ambiguous. The 3x3 special cases of `ConstSizeMatrix`
(`if constexpr (dataSize == 9)`, #3418) stay for `Matrix3DF`. The unit tests, `src/Tests/SlimMatrixUnitTests.h`,
compare every operation bitwise with `ConstSizeMatrix` on non-symmetric, non-integer values for 2x2 to 6x6.

## 3. The kernels of EXUmath

The products of the run-time sized matrices are free function templates in `namespace EXUmath` (`Matrix.h`), one body
each; the result mode is the first template argument:

```cpp
enum class ResultMode { set, add, subtract };   //set: resize the result; add, subtract: check its size
MultMatrixVector<mode>(m, v, r)                  //r = m v
MultMatrixTransposedVector<mode>(m, v, r)        //r = m^T v; element type of the product (Real or AutoDiff)
MultMatrixMatrix<mode>(m1, m2, r)                //R = m1 m2, rows outer
MultMatrixMatrixToSubmatrix<mode>(m1, m2, r, row, column)   //the block at (row, column) of r
MultMatrixTransposedMatrix<mode>(m1, m2, r)      //R = m1^T m2; set: rank-1 updates row by row
```

`MultMatrixVectorAdd`, `MultMatrixTransposedVectorAdd` and `MultMatrixTransposedMatrixAdd` are one-line aliases of the
add mode, because that is what a reader searches for (the force projection of the connector interface is
`MultMatrixTransposedVectorAdd`). `MultMatrixVectorSquaredAdd` (r += m times the elementwise square of v, the coordinate-vector constraint) adds
every term into the result, the order its test references have. The loops read the sizes once into locals, and the data
over pointers or `GetUnsafe` with one size check per call; no virtual call, no member that only `MatrixBase` has, so that
the kernels fold to constants for `SlimMatrix` (#3417, #3478, #3481). The template arguments are deduced; there are no
typed wrapper overloads.

The members of `MatrixBase` for blocks: `AddSubmatrix(sm, row = 0, column = 0, factor = 1.)`,
`AddSubmatrixTransposed(...)` alike, `SetSubmatrix(...)`, `MultAdd(factor, matrix)`, the scattered variants with LTG
lists for `GeneralMatrixEXUdense`, and `AddColumnVectorDiff`/`SetColumnVectorDiff` of the numerical Jacobians (#3485).
Not merged with these: the virtual `GeneralMatrix` interface of the dense and sparse system matrices (`LinearSolver.h`),
`MatrixContainer`, the blockwise `RigidBodyMath::ApplyTransformation*`, and `AddMatrixToSparseTripletVector`.
`GeneralMatrixEigenSparse::AddSubmatrix` appends the triplets from the data pointer of the local matrix (#3419).

## 4. The order of the sums

The test references are bitwise in the regular module, and a change of the linear algebra keeps them: every entry of a
product is summed in a local, starting at 0, over k in increasing order, and then written once - set, add and subtract
alike, which gives the bits of r = p, r += p and r -= p (negation is exact). MSVC builds with `/fp:precise` and no
contraction, gcc and clang with `-ffp-contract=off` (`setup.py`), and x64 has no extended precision, so a loop unrolled
or kept in registers gives the same bits; a sum vectorized across k does not. Eigen's fixed 6x6 product (31 ns against
48 of `SlimMatrix`) is faster for that reason and is not followed. A change is checked by the test suite bitwise in the
regular module and against the references in the fast module, and by C++ unit tests that compare with the operation it
replaces.

## 5. Expression templates: the transposed view, not more

Every operator of the vector and matrix classes is eager and returns a new object. Full expression templates (Eigen-like)
are not used:

- the debugger: a line `v = a + s*b` steps into `operator*` and `operator+`, each a three-line loop over plain vectors
  in the watch window, not into node types (a CLAUDE.md invariant: stepping from Python into the item code in VS2022);
- `auto x = a + s*b` would hold references and dangle, which no compiler prevents;
- lazy products read `v` while writing `v = A*v`;
- the measured gain is none (section 6.4): for `Real` on `SlimVector<3>` the compiler removes the temporaries; heap
  temporaries do not occur in hot code, because the solvers use `CopyFrom` and `MultAdd` on `ResizableVectorParallel`
  and the item code the stack types.

What exists instead (`SlimMatrix.h`, `SlimVector.h`):

- **`Transposed(A)`** (#3479): a `TransposedView` of an lvalue (a reference) or a `TransposedCopy` of an rvalue (the
  matrix kept, so `auto At = Transposed(node->GetRotationMatrix())` cannot dangle). Only `operator*` with a
  `SlimVectorBase` or a `SlimMatrixBase` takes it, evaluated at once by `MultTransposedVector` and `MultTransposedMatrix`
  - the same bits as `A.GetTransposed() * x`; any other use is a compile error. The hot item code (joints, connectors,
  rigid-body loads, 63 places) is written `Transposed(A) * x` (#3483). Run-time sized matrices use the `EXUmath` kernels.
- **`SlimVectorBase::MultAdd(s, w)`** (#3484): `v += s*w` without a temporary, as `VectorBase` and
  `ConstSizeVectorBase` have it.

## 6. The benchmark

### 6.1 How to run it

```python
import exudyn as exu
results = exu.special.RunLinalgBenchmark(minimumTime=0.05, numberOfThreads=16)
#list of dicts: group, library, operation, size, threads, nsPerCall, checkSum
```

The source is `src/Linalg/linalgBenchmark.h`, compiled into every build (#3410); each operation runs in doubling batches
until `minimumTime` has passed, a check sum keeps the compiler from removing it. Run it in both modules - the fast one by
`exudev build --fast` and `EXUDYN_MODULE=fast` - before and after every change of `src/Linalg`, together with
`exudev perf` and `exudev perf --fast`, because a kernel gain must show in the solver timers.
`python/testing/test_linalgBenchmark.py` checks the groups, libraries and entries, not the times;
`tools/benchmarks/avx2Benchmark.py` is the counterpart on the level of the solvers.

| group | what |
|---|---|
| `vector` | `Vector`, `ConstSizeVector`, `ResizableVectorParallel` `+=`, `*=`, `MultAdd`, sizes 3 to 200000, across the threading limit |
| `small` | `Matrix3D`, `SlimMatrix`, `ConstSizeMatrix` 6x6, `HomogeneousTransformation`, `SlimVector` |
| `temporaries` | expressions with the temporaries of the eager operators against the same without, `Real` and `AutoDiff<12>` (#3487) |
| `jacobian` | J^T f and J^T K J of a 3 x n Jacobian, n = 6 ... 24 |
| `connector` | J^T K and (J^T K) J into a block of a 6 x n marker Jacobian (n = 6, 7, 12), as `CObjectConnector` computes them; 3x3 times 3 x n of the contacts (#3480) |
| `dense` | `Matrix * Vector`, `InvertSpecial` and the solve of the dense solver, against Eigen's `PartialPivLU` |
| `assembly` | local 12 x 12 Jacobians of a chain into the sparse triplets, `FinalizeMatrix`, and into a known pattern |
| `autodiff` | `AutoDiff<12>` products as in the analytic connector Jacobians |

Libraries: `Exudyn`, `Eigen` (dynamic and fixed sizes) and `prototype` (a row-major matrix of compile-time size with plain
loops, `LinalgBenchmarkFixedMatrix`). Eigen 3.3.7 under MSVC is no reference for small fixed products (`Matrix3d *
Matrix3d` 41 ns, 7 with `lazyProduct`; J^T K J at n = 6 550 ns); there the prototype is, and Eigen is the reference for
vectors, matrix times vector, the dense LU and products from n = 12 on.

### 6.2 Results

AMD Ryzen 9 9950X, Windows 11, MSVC 14.44 with the options of `setup.py`, Eigen 3.3.7, 2026-11-11 to 2026-11-13; ns per
call, **regular / fast module**. Single differences of 20-30 % between two runs of an unchanged kernel are the noise.

| operation | n | before the changes | now | Eigen | prototype |
|---|---:|---:|---:|---:|---:|
| `Vector +=` | 100 | 47.9 / 20.0 | 12.8 / 6.9 | 24.2 / 8.7 | |
| `Vector MultAdd` | 500 | 348 / 179 | 57.9 / 27.0 | 104 / 49.9 | |
| `Matrix * Vector` | 100 | 14.5u / 14.3u | 1.9u / 1.9u | 783 / 528 | |
| dense solve (inverse times rhs) | 24 | 518 / 376 | 116 / 115 | 322 / 295 (LU) | |
| `SlimVector<3>` `v = v + w*s` | 3 | 5.5 / 5.7 | 2.8 / 2.7 | 0.8 | |
| `Matrix3D * Vector3D` | 3 | 7.2 / 3.9 | 4.2 / 4.1 | 3.6 | |
| `Matrix3D * Matrix3D` | 3 | 21.3 / 17.9 | 8.5 / 7.7 | 44 | 8.4 / 8.7 |
| 6x6 times vector | 6 | 25.0 / 18.8 | 9.8 / 10.2 | 8.8 | |
| 6x6 times 6x6 | 6 | 92.8 / 91.0 | 48.2 / 47.4 | 31 | 45.2 / 44.9 |
| J^T K J, `SlimMatrix` 3 x 6 | 6 | 90.7 / 101 | 24.6 / 23.3 | 552 | 35.7 / 35 |
| J^T K J, `ResizableMatrix` 3 x 24 | 24 | 1054 / 1189 | 350 / 341 | 316 | 436 / 437 |
| (J^T K) J into a block | 6 / 12 | 171 / 180, 652 / 682 | 74 / 71, 176 / 260 | | |
| `AddSubmatrix` 12 x 12 into triplets, 10 objects | 10 | 4135 / 1481 | 1.4u / 1.4u | | |

What remains: below 12 elements the call dominates (2.2-2.8 ns per vector operation of any class, Eigen's `VectorXd` the
same); only compile-time sizes go below it. `ConstSizeVector<n>` carries its size at run time and is 3-4 times slower
than a fixed loop. Matrix times vector is 0.19 ns per multiply-add from n = 100 on, Eigen 0.05-0.1. `InvertSpecial` is as
fast as `PartialPivLU` up to n = 200 and 3 times faster at 500. `AutoDiff<12>` costs 5 times `Real` for 13 values.
16 threads at n = 20000 are 2.5 times slower than one; at 200000 they gain 2 times.

### 6.3 On the solver level

| change | `exudev perf`, total | rigid-body models |
|---|---|---|
| pointer loops of the kernels and `SlimVector`, `AddSubmatrix` (#3417-#3419) | regular -11 %, fast -13 % | |
| `Matrix3D` as `SlimMatrix` (#3459, against `ConstSizeMatrix<9>`) | regular -1.4 %, fast -3.1 % | -10 to -17 % |
| one kernel per product with `ResultMode` (#3481) | regular -4.8 %, fast within the noise | implicit -9 to -19 %; `perfConnectorInterface` rigid implicit -34 % (fast) |
| `Transposed(A) * x` in the item code (#3483) | within the noise | |

The multithreaded models (`perf3DRigidBodies`, the contact model) vary by up to 35 % between runs and do not decide.

### 6.4 The temporaries of the eager operators (#3487)

Best of three runs, ns per call, regular / fast; M1b cycles through eight independent input sets (throughput, as the
item code), M1a is a chain.

| expression | operators | one loop | other |
|---|---:|---:|---:|
| M1a `v = v + w*s`, `SlimVector<3>` | 2.82 / 2.81 | 2.29 / 0.93 | `MultAdd` 0.52 / 0.50 |
| M1b `c = a*s1 + b*s2 - d`, `SlimVector<3>` | 0.77 / 0.77 | 1.63 / 0.77 | |
| M1b, `SlimVectorBase<AutoDiff<12>,3>` | 46.6 / 69.3 | 12.8 / 15.8 | |
| M1b, `Vector` (heap) | 96.1 / 91.5 | | |
| M1d `Aj^T (A1 w1 - A0 w0)`, `Matrix3D` | `GetTransposed()` 9.19 / 9.24 | no temporaries 10.0 / 6.70 | `Transposed()` 9.12 / 9.19 |
| M1e `A^T B`, `Matrix3D` | `GetTransposed()` 8.76 / 8.25 | | `Transposed()` 7.36 / 6.80 |

For `Real` the temporaries cost nothing; for `AutoDiff<12>` they cost 3.6-4.4 times (each temporary 39 doubles), but
the force by automatic differentiation is at most 1.4 % of a run (50 rigid bodies on `RigidBodySpringDamper`, a Jacobian
in every Newton iteration) and about 0.1 % with modified Newton (#3489).

### 6.5 The system matrix

- `FinalizeMatrix` (`setFromTriplets`) is 2-7 % of the solver time of sparse chains of many small objects with full
  Newton, below 2 % with modified Newton (#3420); adding into a known pattern would be 12 times faster than triplets plus
  `setFromTriplets`, but gains at most these few percent. The levers are the factorization (`SparseLU`, up to 58 %) and
  the Jacobian of `RigidBodySpringDamper` (up to 66 % of its chain).
- No vector is allocated during the steps of the ten performance models; all allocations are in the initialization of
  a solve (`exudyn.special.InfoStat`), so `ResizableVector` and `Vector` stay separate classes.
- Eigen 5.0.1 in place of 3.3.7 (#3426) builds unchanged; `SparseLU` and `setFromTriplets` are the same within the
  noise, the dense LU is faster in the fast module, small fixed sizes are slower (which Exudyn does not use); 10 of 333
  test results move by round-off, the contact models up to 3e-8.

## 7. Decisions

| decision | why |
|---|---|
| matrices of fixed rows and columns, `SlimMatrix`, for `Matrix3D` and `Matrix6D`; no switch back (#3456, #3458, #3459, #3467) | 6x6 product and J^T K J 2-2.5 times faster, the rigid models 10-17 %, nothing slower, the test suite bitwise (also gcc 13.3) |
| `ConstSizeMatrix` stays for sizes chosen at run time (G matrices, beam and ANCF elements), `ResizableMatrix` for the marker and connector Jacobians | from n = 12 on the run-time kernels are within 15 % of a compile-time loop |
| the rigid body not templated on its number of rotation coordinates (#3463) | bitwise equal, but -6 to +2 % on the rigid models: noise; the node gives G in few operations (#3409) |
| no Eigen fixed sizes in the items | slower than plain loops with MSVC (3.3.7 and 5.0.1); expression templates to step through in the debugger |
| one kernel per product with `ResultMode`, plain names, no wrapper overloads, dead kernels removed (#3478, #3481, #3485) | the set and add variants had drifted apart (loop forms, `Real`-only, checked access); about 450 lines became about 200 |
| every sum from 0 over k increasing, written once (section 4) | the test references stay bitwise |
| no expression templates; `Transposed(A)` and `SlimVectorBase::MultAdd` instead (#3479, #3483, #3484, #3487, #3489) | debugging, dangling `auto`; no measured gain for `Real`, at most about 1 % for `AutoDiff` |
| `ResizableVector` not merged into `Vector` (#142) | no allocations during the steps; `operator[]` is inline, its cost is the range check of the regular module, which the pointer loops keep out of the kernels |
| no pattern mode of the sparse system Jacobian (#3420) | `FinalizeMatrix` is 2-7 % with full Newton, below 2 % with modified Newton |
| Eigen 3.3.7 kept (#3426) | 5.0.1 gains nothing in the sparse factorization and `setFromTriplets` |
| the no-rotation flag of `HomogeneousTransformation` kept (#3405) | 44 % of H v and 36 % of H1 H2 for a translation, 4 % cost with rotation |
| the benchmark in every build, `exudyn.special.RunLinalgBenchmark` (#3410) | the same compiler options as the module; a change of `src/Linalg` is measured in both modules before and after |
