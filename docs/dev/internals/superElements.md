# The superelements inside

How ObjectGenericODE2, ObjectFFRF and ObjectFFRFreducedOrder give their mass matrix and Jacobian to the system as
sparse triplets, and how MarkerSuperElementPosition and MarkerSuperElementRigid reach their mesh nodes. For whoever
changes these items; how CSystem assembles the local Jacobians is {doc}`systemJacobians`, what a body gives the solver
in general is {doc}`userItems`.

## 1. The objects

`CObjectSuperElement` (`src/System/CObjectBody.h`) is the base of the three objects (and of ObjectKinematicTree, whose
marker is in {doc}`systemJacobians`). Its mesh nodes are what the markers see; the coordinates are those of its nodes.

| object | coordinates | stored matrices | mass matrix to the system | ODE2 Jacobian |
|---|---|---|---|---|
| ObjectGenericODE2 | the nodes' | massMatrix, stiffnessMatrix, dampingMatrix: `PyMatrixContainer`, dense or triplets as given | `CopyOrAddTriplets` in global indices, in the format given | the stiffness and damping matrices in their format, or the jacobianUserFunction (`CObjectGenericODE2::ComputeJacobianODE2_ODE2`) |
| ObjectFFRF | rigid node + 3 per mesh node | massMatrixFF, stiffnessMatrixFF, dampingMatrixFF: triplets; PHItTM dense 3 x nFF | triplets with `sparseMassMatrix` (Section 2) | triplets, analytic (Section 3) |
| ObjectFFRFreducedOrder | rigid node + nModes | the reduced matrices: triplets; modeBasis, outputVariableModeBasis: dense | dense (nRigid+nModes)^2, the reduced mass matrix added by `AddToDenseMatrix` | dense, analytic (#3212, {doc}`systemJacobians`) |

The Python side gives the matrices as triplets: `ObjectFFRFinterface.AddObjectFFRF` by
`MatrixContainer.SetWithSparseMatrix(..., useDenseMatrix=False)`, `AddObjectFFRFreducedOrder` by
`SetWithDenseMatrix(..., useDenseMatrix=False)`, which drops exact zeros (`PyMatrixContainer.cpp`). The modes stay dense:
they are dense by nature.

The reduced-order body keeps a dense element mass matrix: it has the size of the modes, independent of the mesh, and
triplets would not pay (#2182).

## 2. Sparse element matrices: the interface to CSystem

`EXUmath::MatrixContainer` (`src/Linalg/MatrixContainer.h`) holds a dense `ResizableMatrix` or a `SparseTripletMatrix`,
switched by `useDenseMatrix`. CSystem sets it dense before each object; an object may switch it to sparse and append
triplets **in global indices**, through the `ltg` argument of `ComputeMassMatrix` and `ComputeJacobianODE2_ODE2`. Both
system matrix kinds accept both (`CSystem::ComputeMassMatrix`, `AddLocalJacobianODE2`/`AppendLocalJacobianODE2`): a
dense element matrix goes into a sparse system matrix entry by entry, n^2, and triplets into a dense system matrix one
by one.

Two functions of MatrixContainer serve the superelements (#2183), both in sparse mode, both appending without summing
duplicates (Eigen sums them when the sparse matrix is built):

- `AppendSubmatrixAsTriplets(matrix, ltg, rowOffset, columnOffset, transposed)`: the nonzero entries of a dense block,
  row i at `ltg[rowOffset+i]`, or its transpose;
- `AppendTripletsWithOffset(tripletMatrix, ltg, rowOffset, columnOffset)`: a stored triplet matrix, shifted.

`mbs.ComputeItem(body, exu.ComputeItemType.MassMatrix)` calls `ComputeMassMatrix` with local indices and turns triplets
into the dense matrix of the body (`MainSystem.cpp`), so it works for every body that returns a sparse mass matrix.

### The mass matrix of ObjectFFRF

`CObjectFFRF::ComputeMassMatrix` appends the blocks Mtt (3 x 3), Mtr/Mrt (3 x nRot), Mtf/Mft (3 x nFF, `A PHItTM`),
Mrf/Mfr (nRot x nFF), Mrr as their nonzeros, and Mff as the stored triplets of `massMatrixFF`, in global indices. The
number of entries is nnz(Mff) plus about 14 nFF; no matrix of nFF^2 is allocated.

The sparse path is taken when `sparseMassMatrix` is True (the default, #3449) and there is no `massMatrixUserFunction`,
`computeFFRFterms` is True and `massMatrixFF` is sparse. Otherwise the element matrix is dense of all coordinates; Mff
is then added from the triplets by `AddToDenseMatrix`, without a dense copy.

Measured: an NGsolve block 1 x 0.1 x 0.1 m of linear tetrahedra, ObjectFFRF on a spherical joint at one end, 20 steps
of generalized-alpha with modified Newton, the numerical Jacobian; solver timers in s, `sparseMassMatrix` False / True:

| nodes | linear solver | massMatrix False | True | total False | True |
|---:|---|---:|---:|---:|---:|
| 166 | EigenSparse | 0.024 | 0.007 | 0.186 | 0.168 |
| 166 | EigenDense | 0.038 | 0.010 | 0.208 | 0.179 |
| 486 | EigenSparse | 0.185 | 0.022 | 1.787 | 1.645 |
| 486 | EigenDense | 0.327 | 0.076 | 2.160 | 1.879 |
| 1525 | EigenSparse | 1.571 | 0.080 | 24.07 | 22.53 |

The coordinates agree to 1e-16. Test model `objectFFRFsparseMassMatrixTest.py` (the rotor of 115 nodes): the mass
matrix of both paths equal to the bit, the motion with EigenDense equal to the bit, with EigenSparse within 2e-12.

## 3. The ODE2 Jacobian of ObjectFFRF (#3447)

`CObjectFFRF::ComputeJacobianODE2_ODE2` returns `factorODE2 dLHS/dq + factorODE2_t dLHS/dq_t` as triplets in global
indices. With the local positions rF and velocities cF_t of the mesh nodes, omegaTilde = I x tilde(omega) (block
diagonal over the nodes), a = omegaTilde rF, b = omegaTilde cF_t, E = rfTilde^T M omegaTilde:

- K and D as stored, times the factors;
- by the mesh coordinates, analytic: the mesh rows M (I x (tilde(omega)^2 dq + 2 tilde(omega) dq_t)), from the triplets
  of M; the translation rows A tilde(omega) PHItTM omegaTilde dq + 2 A PHItTM omegaTilde dq_t; the rotation rows per
  node i, -G^T ((tilde(omega) (tilde((M a)_i) + E_i) + 2 tilde((M b)_i)) dq_i + 2 E_i dq_t_i);
- by the rotation parameters and their velocities by forward differences of `ComputeFrameTerms` - the quadratic velocity
  vector and the force vector, which `ComputeODE2LHS` uses as well -, with A and G of the node's parametrization at the
  perturbed parameters, so the direction along the Euler parameters is in it. The terms do not depend on the
  translation.

`GetAvailableJacobians` declares the functions on Euler parameters and Tait-Bryan angles, with `computeFFRFterms` and
without a `forceUserFunction`; otherwise, and with `numericalJacobian = True`, the system differentiates the object by
all of its coordinates, a dense block. M(q) q_tt is not differentiated, as for all bodies.

Measured: the block of Section 2, 20 steps, modified Newton, EigenSparse, `numericalJacobian` True / False:

| nodes | jacobianODE2 True | False | total True | False |
|---:|---:|---:|---:|---:|
| 166 | 0.073 s | 0.001 s | 0.167 s | 0.095 s |
| 486 | 0.713 s | 0.004 s | 1.596 s | 0.958 s |
| 1525 | 8.193 s | 0.015 s | 24.09 s | 15.96 s |

The coordinates agree to 1.6e-15; test model `objectFFRFanalyticJacobianTest.py`. At 1525 nodes 12.3 of the remaining
14.2 s are the reaction forces of the spherical joint on its MarkerSuperElementPosition (#3452): the marker Jacobian
is a dense 3 x nODE2 matrix (Section 4). ObjectFFRF is kept mainly for comparison with ObjectFFRFreducedOrder, so this
cost is accepted.

## 4. The interface of the superelement markers (#3450, #2184)

A marker on mesh nodes i with weights w_i needs sums over these nodes. What depends only on the reference
configuration and the marker parameters is computed once and kept in `SuperElementMarkerInterface`
(`src/System/SuperElementMarkerInterface.h`), a member of each marker:

- p_0 = sum_i w_i p_i^ref (`referencePosition`), in the body frame;
- for MarkerSuperElementRigid the weighting W of the rotation: the scalar W = sum_i w_i |p_i|^2 (`rotationFactor`), or
  with `useAlternativeApproach` the inverse of W = -sum_i w_i tilde(p_i)^2 (`rotationMatrixInverse`), p_i = p_i^ref - p_0;
  the weighted rotation is W^{-1} sum_i w_i p_i x (u_i - sum_j w_j u_j);
- for ObjectFFRFreducedOrder with `precomputeMarkerModes` (default True) the matrices, 3 x nModes,
  Pm = sum_i w_i Psi_i (`positionModes`) and Rm = W^{-1} (sum_i w_i tilde(p_i) Psi_i - tilde(sum_i w_i p_i) Pm)
  (`rotationModes`): the weighted displacement is Pm zeta, the weighted rotation Rm zeta, their velocities with zeta_t.

The flow:

- `CMarker::PostAssemble(cSystemData)`, called by Assemble after the objects' `PostAssemble`, calls
  `CObjectSuperElement::InitializeMarkerInterface`; `CObjectFFRFreducedOrder` overrides it to add Pm and Rm.
- The marker asks the superelement for `GetMarkerLocalPosition`, `GetMarkerLocalVelocity`, `GetMarkerLocalRotation`,
  `GetMarkerLocalAngularVelocity` with the interface, and for its Jacobians by `GetAccessFunctionSuperElement`; the
  frame comes from `CObjectSuperElement::GetReferenceFrame`. The base class sums over the mesh nodes;
  ObjectFFRFreducedOrder multiplies Pm or Rm with the modal coordinates when the interface has them (`HasModes()`).
- `CMarker::ParametersHaveChanged`, called by the generated `SetParameter` and `SetWithDictionary` of every marker,
  sets `isInitialized = false`; `ValidMarkerInterface` then computes the part of the mesh nodes into a temporary on
  every evaluation, without the modes, until the next Assemble. So a changed `weightingFactors` takes effect at once.
  The interface is written only in `PostAssemble`, serially, and read in the parallel loops.
- The Jacobians are 3 x nODE2 of the object, dense: the translational one [I, -A tilde(p_local) G_local, A (w_i
  node Jacobians)] on ObjectFFRF and ObjectGenericODE2, [I, -A tilde(p_local) G_local, A Pm] on ObjectFFRFreducedOrder;
  the rotational one W^{-1} w_i tilde(p_i) per mesh node, or [0, A G_local, A Rm]. The tangent operator TexpSO3 of the
  weighted rotation (`rotTangentCorrection`, with `rotationsExponentialMap > 0` and
  `experimental.markerSuperElementRigidTexpSO3`) multiplies W^{-1} in the alternative approach only. The rotational
  Jacobian of the base class requires a superelement without reference frame and 3 coordinates per mesh node, so
  MarkerSuperElementRigid works on ObjectGenericODE2 and ObjectFFRFreducedOrder, not on ObjectFFRF.
- The regularity check of W (`checkPreAssembleConsistenciesMarkers.cpp`) uses the same p_0, without the offset of
  `localHT`.

Measured: an NGsolve block 0.2 x 0.4 x 0.4 m, Hurty-Craig-Bampton modes with RBE2 interfaces at both ends, clamped at
one end by MarkerSuperElementRigid, a force and a torque on the other; 200 steps, modified Newton, EigenSparse;
the marker time, `precomputeMarkerModes` False / True:

| nodes | interface nodes | modes | False | True | factor |
|---:|---:|---:|---:|---:|---:|
| 676 | 136 / 135 | 10 | 0.102 s | 0.003 s | 33 |
| 676 | 136 / 135 | 22 | 0.236 s | 0.006 s | 38 |
| 2203 | 327 / 329 | 10 | 0.242 s | 0.003 s | 76 |
| 2203 | 327 / 329 | 22 | 0.565 s | 0.006 s | 90 |
| 5234 | 613 / 618 | 10 | 0.484 s | 0.003 s | 148 |
| 5234 | 613 / 618 | 22 | 1.102 s | 0.006 s | 171 |

The positions agree to 2e-15; the computation at Assemble takes less than a millisecond. Test model
`objectFFRFreducedOrderMarkerModesTest.py`: the rotor with RBE2 and RBE3 interfaces and 0 to 11 eigenmodes, both
settings within 6e-13, also with weights changed after Assemble.

## 5. Decisions

| decision | reason |
|---|---|
| the element matrices go to CSystem as triplets in global indices, through the existing MatrixContainer | CSystem needed no change; ObjectGenericODE2 already did so |
| the switches are object parameters - `ObjectFFRF.sparseMassMatrix`, `ObjectFFRF.numericalJacobian`, `ObjectFFRFreducedOrder.precomputeMarkerModes` -, not flags in `exudyn.special` (#3449, #3446) | they are kept with the model; both paths stay as a reference for each other |
| the reduced-order body keeps its dense element mass matrix (#2182) | its size is that of the modes; the reduced matrices are triplets already |
| the marker interface is computed at Assemble and stored in the marker, not cached lazily | read-only in the parallel loops, so thread safe; a changed parameter falls back to the sums over the nodes until the next Assemble |
| the Jacobian of ObjectFFRF by the rotation parameters by differences of `ComputeFrameTerms` | the same function as the left-hand side, so both agree for every parametrization of the node; few columns |
| the reaction forces on MarkerSuperElementPosition of ObjectFFRF are not optimized (#3452) | ObjectFFRF is kept mainly for comparison with ObjectFFRFreducedOrder |
