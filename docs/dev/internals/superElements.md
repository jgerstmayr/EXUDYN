# The superelements inside

How ObjectGenericODE2, ObjectFFRF and ObjectFFRFreducedOrder give their mass matrix and Jacobian to the system as
sparse triplets, how MarkerSuperElementPosition and MarkerSuperElementRigid reach their mesh nodes, and how
MarkerSuperElementRigid computes its rotation. For whoever
changes these items; how CSystem assembles the local Jacobians is {doc}`systemJacobians`, what a body gives the solver
in general is {doc}`userItems`. The interfaces with polynomial fields (FlexibleIE, PolynomialIE,
MarkerSuperElementInterface) are in {doc}`interfaceElements`.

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
- for MarkerSuperElementRigid the weighting W of the rotation: for `rotationMode` Standard the scalar
  W = sum_i w_i |p_i|^2 (`rotationFactor`), for Alternative and BestFit the inverse of W = -sum_i w_i tilde(p_i)^2
  (`rotationMatrixInverse`), p_i = p_i^ref - p_0; the weighted rotation is W^{-1} sum_i w_i p_i x (u_i - sum_j w_j u_j);
- for ObjectFFRFreducedOrder with `precomputeMarkerModes` (default True) the matrices, 3 x nModes,
  Pm = sum_i w_i Psi_i (`positionModes`) and Rm = W^{-1} (sum_i w_i tilde(p_i) Psi_i - tilde(sum_i w_i p_i) Pm)
  (`rotationModes`): the weighted displacement is Pm zeta, the weighted rotation Rm zeta, their velocities with zeta_t;
  for BestFit, instead of Rm, the matrices of the best fit (Section 5).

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
  the rotational one W^{-1} w_i tilde(p_i) per mesh node, or [0, A G_local, A Rm], times the tangent operator of
  Section 5. The rotational Jacobian of the base class requires a superelement without reference frame and 3
  coordinates per mesh node, so MarkerSuperElementRigid works on ObjectGenericODE2, ObjectSolidFEM and
  ObjectFFRFreducedOrder, not on ObjectFFRF.
- On a superelement whose mesh nodes are its nodes (ObjectGenericODE2, ObjectSolidFEM), the Jacobians of a marker have
  only the columns of the frame and of its mesh nodes (`InitializeMarkerCoordinates`, `globalODE2Coordinates`,
  `meshNodeColumns`, called by `AssembleCoordinates`), so a joint on a face of a large mesh is not differentiated by all
  coordinates; a mesh node given twice, or further nodes with ODE2 coordinates, fall back to all coordinates of the
  object (#3614).
  Test model `markerSuperElementCoordinatesTest.py`.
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

## 5. The rotation of MarkerSuperElementRigid

`rotationMode` (`MarkerRotationMode`; the integers 0 to 2 are accepted) selects how the rotation of the interface
follows from its mesh nodes; why each mode fits which body, with the measurements, is in the manual,
{ref}`sec-theory-cms-interfacerotation`. With the frame $\mathbf A$ of the superelement (the identity without one), the
reference positions $\mathbf p_i = \mathbf p_i^{ref} - \mathbf p_0$, the positions $\mathbf x_i$ and velocities
$\mathbf v_i$ of the mesh nodes in the frame, and their weighted means $\bar{\mathbf x}$, $\bar{\mathbf v}$:

| mode | rotation | angular velocity in the frame | rotation Jacobian in the frame |
|---|---|---|---|
| Standard (0), deprecated | $\mathbf A\exp(\boldsymbol\theta)$, $\boldsymbol\theta = W^{-1}\sum_i w_i\,\mathbf p_i\times(\mathbf u_i - \bar{\mathbf u})$, $W$ the scalar | $\mathbf T_{\exp}(\boldsymbol\theta)^{\mathrm T}\dot{\boldsymbol\theta}$ | $\mathbf T_{\exp}(\boldsymbol\theta)^{\mathrm T} W^{-1} w_i\tilde{\mathbf p}_i$ |
| Alternative (1), default | the same with the matrix $\mathbf W$ | the same | $\mathbf T_{\exp}(\boldsymbol\theta)^{\mathrm T}\mathbf W^{-1} w_i\tilde{\mathbf p}_i$ |
| BestFit (2) | $\mathbf A\mathbf R$, $\mathbf H = \mathbf R\mathbf S$ the polar decomposition of $\mathbf H = \sum_i w_i(\mathbf x_i - \bar{\mathbf x})\mathbf p_i^{\mathrm T}$ | $\mathbf M^{-1}\sum_i w_i(\mathbf R\mathbf p_i)\times(\mathbf v_i - \bar{\mathbf v})$, $\mathbf M = \mathrm{tr}(\mathbf S)\mathbf I - \mathbf R\mathbf S\mathbf R^{\mathrm T}$ | $\mathbf M^{-1} w_i\,\widetilde{\mathbf R\mathbf p_i}$ |

(the Jacobian per mesh node, times $\mathbf A$ and the node Jacobian; the frame columns as in Section 4.)

- **The consistent tangent operator**: the angular velocity and the rotation Jacobian are the exact rate of the
  rotation, so that the reaction moment of a joint does no work on the marker. For $\exp(\boldsymbol\theta)$ in the
  frame the operator is the transposed $\mathbf T_{\exp}^{\mathrm T}$ (`EXUlie::TExpSO3`):
  `CMarkerSuperElementRigid::GetWeightedAngularVelocity` applies it to the angular velocity, `ComputeJacobians` passes
  it as `rotTangentCorrection` to `GetAccessFunctionSuperElement`, which multiplies it with $W^{-1}$ in both
  approaches, in the base class and with the precomputed `rotationModes`. `GetAngularVelocityLocal` turns the angular
  velocity by the transposed relative rotation, $\exp(\boldsymbol\theta)$ or $\mathbf R$. The best fit has no tangent
  operator: its formula is the exact rate of $\mathbf R$ (from the skew part of
  $\dot{\mathbf H}\mathbf R^{\mathrm T}$).
- **The deprecated parameters**: `rotationsExponentialMap` (default 2; 3 is the same) selects the operator - 0 a
  linearized rotation $\mathbf I + \tilde{\boldsymbol\theta}$ without operator, 1 the exponential map without
  operator, 4 to 6 other variants, none consistent; `useAlternativeApproach` forwards to `rotationMode`. Both are
  removed in 2031. `experimental.markerSuperElementRigidTexpSO3 = 0` leaves the operator out of the Jacobian only.
- **The polar decomposition** (`CObjectSuperElement::BestFitRotationOfMatrix`): the eigenvectors $\mathbf v_k$ of
  $\mathbf H^{\mathrm T}\mathbf H$ by cyclic Jacobi rotations (only square roots, portable), descending;
  $\mathbf u_k = \mathbf H\mathbf v_k/|\cdot|$ for the first two, orthogonalized, $\mathbf u_2 = \mathbf u_0\times\mathbf
  u_1$, $\mathbf v_2 = \mathbf v_0\times\mathbf v_1$, $\mathbf R = \sum_k\mathbf u_k\mathbf v_k^{\mathrm T}$ - a
  rotation also for a plane node set (rank 2) and for $\det\mathbf H < 0$. Mesh nodes on one line raise a ModelError.
  It returns $\mathbf R$ and $\mathbf M^{-1}$ with $\mathbf S$ the symmetric part of $\mathbf R^{\mathrm T}\mathbf H$.
  In the reference configuration $\mathbf M = \mathbf W$, so the best fit is the finite-rotation form of the
  alternative approach; `SuperElementMarkerInterface` keeps $\mathbf W^{-1}$ for it (`alternativeApproach` and
  `bestFit` set), and the check before Assemble requires $\mathbf W$ regular for Alternative and BestFit.
- **The precomputed matrices of ObjectFFRFreducedOrder** for BestFit (#3612): $\mathbf H$ is affine in the modal
  coordinates $\mathbf q$, $\mathbf H = \mathbf H_0 + \sum_m q_m\mathbf H_m$, with
  $\mathbf H_0 = \sum_i w_i\mathbf p_i^{ref}\mathbf p_i^{\mathrm T} - \mathbf p_0(\sum_i w_i\mathbf p_i)^{\mathrm T}$ and
  $\mathbf H_m = \sum_i w_i\boldsymbol\Psi_{i,m}\mathbf p_i^{\mathrm T} - \mathbf P_{m}(\sum_i w_i\mathbf p_i)^{\mathrm T}$
  ($\mathbf P_m$ the column $m$ of Pm), stored as `bestFitMatrix0` and `bestFitModes` (9 x nModes, entry $(j, k)$ of
  $\mathbf H_m$ in row $3j + k$) instead of `rotationModes`. Per evaluation one $3 \times 3$ matrix and one
  decomposition, independent of the number of mesh nodes; $\dot{\mathbf H} = \sum_m \dot q_m\mathbf H_m$, the angular
  velocity $\mathbf M^{-1}\,\mathrm{vec}(\mathbf R\dot{\mathbf H}^{\mathrm T})$ and the Jacobian columns
  $\mathbf A\mathbf M^{-1}\mathrm{vec}(\mathbf R\mathbf H_m^{\mathrm T})$, $\mathrm{vec}(\mathbf N)_a =
  \epsilon_{abc}N_{bc}$ (`SkewVectorTwice`). Without `precomputeMarkerModes` the base class sums over the mesh nodes.
- **The translation of `localHT`** is a point fixed to the interface: the position adds $\mathbf A_I\mathbf t$ with the
  rotation $\mathbf A_I$ of the interface, the velocity $\boldsymbol\omega\times\mathbf A_I\mathbf t$, the position
  Jacobian $-\widetilde{\mathbf A_I\mathbf t}\,\mathbf J_{rot}$; its rotation turns the marker frame only.
- **Drawing**: `GetWeightedRotations` gives $\boldsymbol\theta$, for the best fit $\log\mathbf R$; the marker is drawn
  with the rotation vector scaled by `deformationScaleFactor`, at the mesh nodes as the superelement draws them.

**Tests and measurements**: `markerSuperElementRigidSolidTest.py` (the cantilever of ObjectSolidFEM under an end
moment, all three modes against the elastica), `markerSuperElementRigidBeamTest.py` (boxes of ObjectFFRFreducedOrder in
joints against tetrahedra cut like the reduced model, RBE2 and RBE3; the modal best fit against the one from the mesh
nodes), `objectFFRFreducedOrderMarkerModesTest.py` (`precomputeMarkerModes` False / True for all three modes). The
study `tools/benchmarks/markerSuperElementRigidInterfaceStudy.py` compares the
three modes at eight levels of deformation on six setups (`run <setup>`, `report`; it needs NGsolve and scipy), with
the results in the manual; `tools/benchmarks/markerSuperElementRigidStudy.py` measures the cantilever and checks the
rate of the best fit against differences of $\mathbf R$.

## 6. Decisions

| decision | reason |
|---|---|
| the element matrices go to CSystem as triplets in global indices, through the existing MatrixContainer | CSystem needed no change; ObjectGenericODE2 already did so |
| the switches are object parameters - `ObjectFFRF.sparseMassMatrix`, `ObjectFFRF.numericalJacobian`, `ObjectFFRFreducedOrder.precomputeMarkerModes` -, not flags in `exudyn.special` (#3449, #3446) | they are kept with the model; both paths stay as a reference for each other |
| the reduced-order body keeps its dense element mass matrix (#2182) | its size is that of the modes; the reduced matrices are triplets already |
| the marker interface is computed at Assemble and stored in the marker, not cached lazily | read-only in the parallel loops, so thread safe; a changed parameter falls back to the sums over the nodes until the next Assemble |
| the Jacobian of ObjectFFRF by the rotation parameters by differences of `ComputeFrameTerms` | the same function as the left-hand side, so both agree for every parametrization of the node; few columns |
| the reaction forces on MarkerSuperElementPosition of ObjectFFRF are not optimized (#3452) | ObjectFFRF is kept mainly for comparison with ObjectFFRFreducedOrder |
| the angular velocity and the rotation Jacobian of MarkerSuperElementRigid are the exact rate of its rotation, $\mathbf T_{\exp}^{\mathrm T}$ in the frame (#3451, #3613) | with another operator the reaction moment of a joint does work, and the alternative approach became unstable at large deformation |
| `rotationMode` Alternative is the default for all bodies, BestFit the mode for superelements without a frame, Standard deprecated (#3613) | on reduced bodies the alternative approach is the closest to tetrahedra and stable; without a frame it loses the moment at large rotations, which the best fit keeps; the standard approach gives half the bending rotation of a flat face |
| the best fit is the rotation of the polar decomposition, not an incremental rotation over the steps (as the distributing coupling of ABAQUS) | the same rotation for a rigid node set, without history and without dependence on the path or the step size |
