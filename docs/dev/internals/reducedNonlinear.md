# The geometrically nonlinear reduced body inside

How a reduced body (`ObjectFFRFreducedOrder`) reaches large deflections: its constant basis enriched by modal
derivatives and nonlinear static snapshots, its whole elastic force evaluated on a few sampled elements with positive
weights (energy-conserving sampling and weighting, ECSW) by the item `ObjectReducedSolidForces`, the exact cubic force
of St. Venant-Kirchhoff material as the reference, and the interface markers in BestFit. What a user does, with the
measurements, is in the manual, {ref}`sec-theory-cms-enrichedbasis` and {ref}`sec-theory-cms-hyperreduction`; the
equations of the item are on its page, {ref}`sec-item-objectreducedsolidforces`. The element formulas come from
`MeshEvaluator` of [solidElements.md](solidElements.md), the package around it is [femPackage.md](femPackage.md), the
stiffening of a prestress, which the hyper-reduced force replaces, is [reducedStiffening.md](reducedStiffening.md);
what is still open is in section 6 of the design note [FEMredesign.md](../design/FEMredesign.md).

## 1. The files

| file | what |
|---|---|
| `python/exudyn/FEM/reducedNonlinear.py` | `_ReducedNonlinearMixin` of `FEMmodel`: `ComputeModalDerivatives`, `ComputeNonlinearSnapshots` with `_StaticPath` (Newton's method of one load path), `EnrichBasis`, `TrainECSW` with `_NNLS`, `ComputeReducedSVKTensors`; `_ReducedSolidForcesData`, the parameters of the item from `fem.hyperReduction` |
| `python/exudyn/FEM/stiffening.py` | `_MeshEvaluator` and `_TangentDerivative`, the derivative of the tangent along a displacement, shared with the stiffening |
| `python/exudyn/FEM/nonlinear.py`, `src/Pymodules/PySolidMeshEvaluator.h` | `MeshEvaluator`: `InternalForces`, `TangentStiffness`, `TangentDirectionalDerivative`, `ProjectedElementForces` of all or of a subset of the elements, in C++ and parallel; `_MaterialsOfElements`, the materials of the evaluator and of the item |
| `python/exudyn/FEM/CMS.py` | `_InertiaRelief`, `_InterfaceNodesAndWeights`; `ObjectFFRFreducedOrderInterface`, which takes the parameters of the item and adds it in `AddObjectFFRFreducedOrder(hyperReduction=True)` |
| `python/exudyn/FEM/FEMcore.py` | the data member `hyperReduction`, saved with the file; the setter of `modeBasis`, which clears it |
| `python/exudyn/FEM/linearAlgebra.py` | `_Factorize` (one factorization of $\mathbf{K}_0$ for all modal derivatives), `_ModeSigns` (the sign of the appended columns) |
| `python/exudyn/misc/mainSystemExtensions.py` | `mbs.CreateFFRFReducedOrderObject(..., hyperReduction=True)`: the item, and the interface markers in `MarkerRotationMode.BestFit` |
| `definitions/itemDefsObjects.py`, `src/ImplObjects/CObjectReducedSolidForces.cpp` | the item: parameters, description, `PreCompute`, `ReducedForces` (force, Jacobian, strain energy) |
| `src/System/checkPreAssembleConsistenciesObjects.cpp` | the checks of the item at `Assemble` |
| `src/Solids/SolidKernel.h`, `src/System/CMaterialSolid.h` | `Solids::ReferenceData`, `ElementForces`, `StrainEnergy`, shared with `ObjectSolidFEM`; the Green-Lagrange strain from the displacement gradient |

## 2. What stays exact, and what becomes nonlinear

The kinetic energy of the reduced body, $\mathbf{p} = \mathbf{r} + \mathbf{A}(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q})$,
gives the mass matrix and the quadratic velocity vector of `ObjectFFRFreducedOrder` exactly for any constant basis
$\boldsymbol{\Psi}$ (Zwölfer and Gerstmayr 2021). The strain energy $U(\boldsymbol{\Psi}\mathbf{q})$ of the
total-Lagrangian mesh does not change under the rigid motion, so the elastic force acts on the modal coordinates only:

$$
\mathbf{f}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q}), \qquad
\mathbf{K}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{K}_T(\boldsymbol{\Psi}\mathbf{q})\,\boldsymbol{\Psi}.
$$

The basis therefore stays linear and constant, enriched by nonlinear shapes: the mass matrix, the quadratic velocity
vector, the markers and their Jacobians are unchanged, and the error lies in the span of $\boldsymbol{\Psi}$ and in the
approximation of $\mathbf{f}_r$. A linear basis cannot represent large rotations inside the body; a link bent by 3.5
rad between its interfaces is reached (section 6), beyond that several bodies, `ObjectSolidFEM` or beams.

## 3. The enriched basis

**`ComputeModalDerivatives`**: $\mathbf{K}_0\boldsymbol{\theta}_{ij} = -(\partial\mathbf{K}_T/\partial\mathbf{u}\cdot\boldsymbol{\psi}_j)\,\boldsymbol{\psi}_i$
for the pairs $i \le j$ of `modeIndices` (by default the columns that vanish at the interface nodes, without rigid
motions). The derivative of the tangent is `_TangentDerivative`, the central difference of two tangents of
`MeshEvaluator`, exact for St. Venant-Kirchhoff; one per $j$, and one factorization of $\mathbf{K}_0$ for all pairs. The
support follows the basis: the nodes of all its interfaces clamped (the derivatives vanish there, consistent with the
fixed-interface modes), inertia relief (`_InertiaRelief`, $\mathbf{R}^\mathrm{T}\mathbf{M}\boldsymbol{\theta} = 0$)
for a basis without interfaces. The pairs are weighted by $a_ia_j\lVert\boldsymbol{\theta}_{ij}\rVert_M$, the
amplitudes by default of equal strain energy ($a_i \sim 1/(\omega_i\sqrt{m_i})$), and those below `tolerance` times the
largest are dropped.

**`ComputeNonlinearSnapshots`**: the nonlinear static states of load paths, `_StaticPath` per path. An interface with
the nodes $\mathbf{X}_i$ and the weighted center $\mathbf{X}_c$ is moved as a rigid surface by
$\mathbf{t} + (\mathbf{R}(\boldsymbol{\theta}) - \mathbf{I})(\mathbf{X}_i - \mathbf{X}_c)$, the second-order rigid
motion that the linear rotation $\boldsymbol{\theta}\times\mathbf{r}$ of a constraint mode lacks by a strain of
$\theta^2/2$; the six directions with both signs (12 paths) and, with `pairs`, two directions with the four
combinations of signs (60 more), the first interface clamped; `loadVectors` as further paths, by inertia relief for a
free body with the loads balanced and $\mathbf{R}^\mathrm{T}\mathbf{M}\mathbf{u} = 0$ by multipliers scaled to the
stiffness. Newton's method from the state of the previous step, the step halved where it fails, an error when it falls
below 1e-4 of a load step. The prescribed increment of a moved interface is carried into the free coordinates by the first tangent
(the linearized predictor): moved alone it distorts the elements at the interface, and Newton took 5 to 16 iterations
instead of 4 to 5. Snapshots that move the interface at which a basis of `frame='firstInterface'` is clamped by more
than 1e-3 of their largest displacement put its rigid-body motion into the basis as soft modes (a mode of 7 rad/s and
twice the deflection in the spin-up beam); the warning `FEM.snapshotsMoveClampedInterface` measures this condition.

**`EnrichBasis`**: the part of the shapes in the span of the basis removed,
$\mathbf{r} = \mathbf{u} - \boldsymbol{\Psi}(\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}\boldsymbol{\Psi})^{-1}\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}\mathbf{u}$
(twice, for the round-off), for a basis in the mean-axis frame also the rigid-body part, so that the frame stays;
shapes inside the span (1e-8) dropped; with `normalize` each remainder scaled to the mass norm 1; the singular value
decomposition in the mass metric (`eigh` of $\mathbf{X}^\mathrm{T}\mathbf{M}\mathbf{X}$), the directions above
`tolerance` times the largest kept, projected once more, mass-orthonormalized and signed by `_ModeSigns`. The existing
columns stay as they are, so that the coordinates of the constraint modes and `fem.interfaces` keep their meaning; the
setter of `modeBasis` clears the stiffening data and `fem.hyperReduction`. The added columns near the cut of the
tolerance are fixed only to the conditioning of the truncated decomposition: a perturbation of the shapes of 1e-13
moves their span by 2e-9.

## 4. The hyper-reduced force

**The approximation** (Farhat et al.):
$\mathbf{f}_r(\mathbf{q}) \approx \sum_e \xi_e\,\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q})$,
$\xi_e > 0$, $\boldsymbol{\Psi}_e$ the rows of the basis of the nodes of element $e$. It is the gradient of
$\sum_e\xi_eU_e(\boldsymbol{\Psi}_e\mathbf{q})$: the tangent is symmetric, positive where the element tangents are, and
a time integration conserves the energy as with the mesh; any elastic law of the kernel.

**`TrainECSW`**, the training matrix $\mathbf{G}$, one column per element (`ProjectedElementForces`):
- the projected element forces at the snapshots $\mathbf{q}_s$ (coordinates, or mesh displacements projected in the
  mass metric), each snapshot block scaled by the norm of its target $\boldsymbol{\Psi}^\mathrm{T}\mathbf{f}(\boldsymbol{\Psi}\mathbf{q}_s)$,
  which is always the force of the whole mesh (`InternalForces`);
- with `linearStiffness` the $m^2$ entries of $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e(\mathbf{0})\boldsymbol{\Psi}_e$,
  by central differences of the projected forces at $\pm\varepsilon\boldsymbol{\psi}_j$
  ($\varepsilon\max|\boldsymbol{\psi}_j|$ = 1e-4 of the mesh size), each entry scaled by $\sqrt{K_{ii}K_{jj}}$ and the
  block then to the norm 1, so that the soft modes count as the stiff ones.

**`_NNLS`**: Lawson-Hanson, numpy only, stopped when $\lVert\mathbf{G}\boldsymbol{\xi}-\mathbf{b}\rVert \le
\tau\lVert\mathbf{b}\rVert$, started from the weights of the former blocks (`scipy.optimize.nnls` has no early stop).
Of the columns within 1e-6 of the largest decrease the first is taken: the mirror elements of a symmetric mesh tie to
1e-11, and a choice by round-off gave another set of the same training residual whose link differed by 4 percent
between environments (#4161); real gaps are 1e-3 and more.

**Streamed** (P20): the elements in a fixed random order (seed 0), blocks of `memoryLimit`/$(8(N_s + 2m)m)$ elements,
each block trained together with the elements kept so far, only the positive weights kept; up to three sweeps over
the blocks while the residual stays above the tolerance (one sweep lost elements dropped early: 2.3e-4 instead of
1e-4); a warning `FEM.trainingTolerance` if it is not reached. The result, `fem.hyperReduction` = {'elementNumbers'
(sorted), 'weights', 'tolerance', 'error', 'basisColumns', 'material' (dicts, None for the stored materials),
'numberOfIntegrationPoints', 'enforceFullIntegration', 'linearStiffness', 'numberOfSnapshots', 'numberOfBlocks'}, is
saved with the `FEMmodel` file and cleared by a new basis; the parameters of the item made from it
(`_ReducedSolidForcesData`) are saved with the file of `ObjectFFRFreducedOrderInterface`.

**`ComputeReducedSVKTensors`**: for St. Venant-Kirchhoff
$\mathbf{K}_T(\boldsymbol{\Psi}\mathbf{q}) = \mathbf{K}_0 + \mathbf{A}_1(\boldsymbol{\Psi}\mathbf{q}) + \mathbf{A}_2(\boldsymbol{\Psi}\mathbf{q},\boldsymbol{\Psi}\mathbf{q})$;
$B_{kij} = \boldsymbol{\psi}_i^\mathrm{T}\mathbf{A}_1(\boldsymbol{\psi}_k)\boldsymbol{\psi}_j$ by `_TangentDerivative`,
$C_{klij}$ by `TangentDirectionalDerivative`$(a\boldsymbol{\psi}_k, \boldsymbol{\psi}_l)$ minus $B_l$, divided by $2a$
(exact for any $a$; a large $a$ reduces the round-off: 2.9e-9 at 0.3 of the size against 3.7e-7 at 1e-2), so
$m(m+3)/2$ derivatives; $f_i = K^{(1)}_{ij}q_j + K^{(2)}_{ijk}q_jq_k + K^{(3)}_{ijkl}q_jq_kq_l$ with $K^{(2)}$ and
$K^{(3)}$ symmetrized in the indices of $\mathbf{q}$. Its cost grows with $m^2$ derivatives and $m^4$ for the force.

## 5. In the system: ObjectReducedSolidForces

`_ReducedSolidForcesData` turns `fem.hyperReduction` into the parameters: the sampled rows of
`GetSolidElements(padded=True)` renumbered into their own nodes, the tetrahedra positively oriented (NETGEN orders
them the other way), the reference positions and the rows of the basis of these nodes, the weights, the materials of
the training (`_MaterialsOfElements`, as the evaluator of the training took them) and the index of the material of
each element if there are several; a hyper-reduction of another number of columns is refused. `ObjectFFRFreducedOrderInterface`
computes it when the interface is created and keeps the error message if it fails, which `AddObjectFFRFreducedOrder`
raises only for `hyperReduction=True`. `AddObjectFFRFreducedOrder` sets `stiffnessMatrixReduced` zero (the item gives
the whole elastic force), builds the damping from the linear reduced stiffness, and adds the item on the
`NodeGenericODE2` of the body (`oReducedSolidForces` in the returned dict).

The item is a body on one node with an empty mass matrix, so that the system assembles it as any body; objects may
share nodes. `PreCompute` (before the parallel loops, again when a change counter of its materials moves) stores per
element the gradients and weights of the integration points (`Solids::ReferenceData`) and the rows of the basis,
contiguous. `ReducedForces` loops serially over the sampled elements: $\mathbf{u}_e = \boldsymbol{\Psi}_e\mathbf{q}$,
`Solids::ElementForces` at rest, the projection; the Jacobian $\sum_e\xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$
dense in the block of the modal coordinates; `PotentialEnergy` the weighted `Solids::StrainEnergy`. The checks at
`Assemble`: the node a `NodeGenericODE2` of $m$ coordinates, the rows of `modeBasis`, the padded rows and their types,
the orientation of the corners, positive weights, the integration rule of every type present, elastic materials only
(no history, no `MaterialSolidUser`), `elementMaterials` empty or one per element.

Measured (one thread, TET10, the default module): per sampled element the force 1.1 µs for $m = 38$ and 1.4 µs for
$m = 71$, the Jacobian 16 and 32 µs, of which $\mathbf{K}_e$ is about 5 µs and the rest its projection
($n^2m + nm^2$ products, $n = 30$); the inner loops of the projection run on raw pointers, as the range checks of
the matrices of the default module cost more than the products (#4202). Forming the projection from the
integration points instead of $\mathbf{K}_e$ costs about the same $nm^2$ (the rank of $\mathbf{K}_e$ is $n$), so
it saves only the 5 µs of $\mathbf{K}_e$; a parallel loop over the elements would nest in the loop of the system over
the objects. The default modified Newton updates the Jacobian rarely: a cantilever ($m = 71$, 227 elements, 400
steps) takes 13 Jacobians in 2173 iterations, 8 percent of the time, the right-hand side the rest; the link of
`ffrfHyperReducedLinkTest.py` ($m = 67$, 37 Jacobians in 737 iterations) 30 percent. The Green-Lagrange strain is formed from the displacement gradient,
$\frac12(\mathbf{H} + \mathbf{H}^\mathrm{T} + \mathbf{H}^\mathrm{T}\mathbf{H})$ (#4151): from
$\frac12(\mathbf{F}^\mathrm{T}\mathbf{F} - \mathbf{I})$ the stiff coordinates of modal derivatives and snapshots had a
residual floor above the default `newton.absoluteTolerance` (the spin-up beam 28 s instead of 0.87 s).

**The interface markers.** `MarkerSuperElementRigid` acts on the constant rows of $\boldsymbol{\Psi}$ of its nodes;
the added columns add Jacobian columns. Modal derivatives with clamped interfaces have zero interface rows; snapshot
columns move the interface nodes by the second-order rigid motion plus stretch. BestFit (the polar decomposition)
ignores the stretch; Alternative (the rotation vector of the displacements) has an error of second order,
$\tfrac12\mathbf{W}^{-1}(\mathbf{J}\boldsymbol{\theta})\times\boldsymbol{\theta}$, $\mathbf{J} = \sum_i w_i\mathbf{p}_i\mathbf{p}_i^\mathrm{T}$.
`CreateFFRFReducedOrderObject(hyperReduction=True)` therefore gives its markers BestFit; an RBE2 interface is rigid
only in the span of the basis, and the markers average it as RBE3 does.

## 6. Measurements behind the decisions

On the cantilever $1\times0.1\times0.1$ of TET10 20 x 2 x 2 (480 elements), SVK, tip load 100 (nonlinear deflection
0.349), static, the full mesh by Newton on `MeshEvaluator`; trained on 5 load paths, validated on others; the largest
error of the tip:

| basis | $m$ | all elements | ECSW 1e-2 / 1e-3 / 1e-4: elements and error |
|---|---|---|---|
| 6 clamped eigenmodes | 6 | 0.83 | - |
| + 10 modal derivatives of modes 1-4 | 16 | 5.5e-3 | 28: 1.4e-2 / 51: 9.7e-3 / 79: 5.4e-3 |
| + 5 snapshots | 11 | 2.1e-3 | - |
| + modal derivatives + snapshots | 21 | 3.1e-4 | 62: 2.2e-3 / 97: 6.6e-4 / 151: 2.6e-4 |

- ECSW of the nonlinear remainder on top of the exact $\mathbf{K}_r\mathbf{q}$ needs fewer elements (22 at 1e-3) but
  fails on validation: errors of 0.2 to 3 and an indefinite reduced tangent; the remainder is a small difference of
  large element forces.
- The linear rows bring the linear frequencies of the sampled model to the tolerance (1.1e-3 at 1e-4 against 2.1e-2
  without, scaled as one block by $\lVert\mathbf{K}_r\rVert$ 5.6e-3, by the diagonal 8.5e-4 at 1e-3) for 5 to 20
  percent more elements.
- DEIM with as many interpolation coordinates as modes, or all of the force POD: 40 to 60 elements, errors 0.1 to 10,
  a tangent asymmetric by 1e-2.
- The sample depends on the basis and the tolerance, not on the mesh: 93 elements at 1e-3 on 3840 elements, 92 on 480.
- Cost on TET10 block meshes (32 threads): an internal force 0.074 s and a tangent 0.19 s at $10^5$ elements;
  `ProjectedElementForces` 1-2 µs per element and snapshot; $\mathbf{G}$ of all $10^5$ elements for $N_s = 100$,
  $m = 30$ is 2.4 GB and about a second: memory, not time, limits the training.
- The SVK tensors against the item, per evaluation: $m = 7$ 0.007 ms (force) against 0.018 / 0.28 ms (force / Jacobian of
  the item); $m = 18$ 0.018 against 0.055 / 1.0 ms; $m = 67$ 4.5 ms and 154 MB, built in 6.8 s, against 0.20 / 7.8 ms.
- BestFit on the link of `ffrfHyperReducedLinkTest.py` ($m = 67$, trained at 1 rad), the error of the end / of the joint
  torque: 0.66 / 6.1 percent at 1 rad, 1.2 / 12 at 2 rad, 4.7 / 23 at 3.5 rad, the same with all elements (the error
  of the basis); Alternative 1.8 / 25 at 0.5 rad, 14 percent / three times at 1 rad, no solution beyond 2 rad. Trained
  at 1.5 rad it is worse (4.8 / 36 at 1.5 rad); without the pairs 9 percent at 1 rad.

## 7. Decisions

| decision | reason |
|---|---|
| a constant basis, enriched, no quadratic manifold (P23 of FEMredesign.md) | the inertia terms and markers stay exact; a manifold makes every inertia term configuration dependent and needs a new object |
| modal derivatives for every solid basis, snapshots where an interface turns | without them a bent solid lacks the axial and thickness shapes (83 percent); a turning interface needs the second-order rigid motion |
| `EnrichBasis` appends and never changes the existing columns | the constraint-mode coordinates of a Hurty-Craig-Bampton basis keep their meaning |
| the whole elastic force by ECSW, the linear stiffness rows in the training, `stiffnessMatrixReduced` zero (P19, replaces P8) | the remainder on top of the exact $\mathbf{K}_r$ loses the stability of ECSW (section 6) |
| ECSW, not DEIM | symmetric tangent, a potential, energy conserving; DEIM was unstable on validation |
| the training streamed in blocks, the target of the whole mesh (P20) | $\mathbf{G}$ grows with $N_smn_e$ |
| an own NNLS with early stop and the fixed choice of ties | few elements; the same sample on every platform (#4161) |
| one item `ObjectReducedSolidForces` on the modal node (P11), SVK and the hyperelastic laws, no history (P10) | the kernel of `ObjectSolidFEM` in one place; the strain energy does not depend on the frame |
| exclusive with geometric and parametric stiffening (P18) | the nonlinear force contains the stiffening when the basis has the centrifugal shapes |
| the SVK tensors a Python function, the reference, no evaluation of the item (P21) | faster than the item only to $m \approx 20$, twenty times slower and 154 MB at the $m = 67$ of a link; SVK only |
| BestFit for the interface markers with `hyperReduction=True`, Alternative otherwise (P22) | Alternative is usable to about 0.25 rad of a nonlinear interface |

## 8. Tests

| test | what it checks |
|---|---|
| `fem/femEnrichedBasisTest.py` | the cantilever with the force of the mesh projected: linear basis, modal derivatives, snapshots against the full mesh; the derivatives symmetric and against differences of static solutions; `EnrichBasis` mass-orthonormal with the existing columns unchanged; the warning of snapshots that move the clamped root; a turned interface; a free body by inertia relief |
| `fem/femHyperReducedForceTest.py` | `TrainECSW`: the stored dict, `ProjectedElementForces` of a subset, the count of elements with the tolerance, streamed against one block, the static tip against the full mesh apart from the training, the linear frequencies; the SVK tensors against the projected force; save and clearing |
| `fem/femReducedSolidForcesTest.py` | the item against the prototype (force to round-off, the analytic against the numerical Jacobian, symmetry); free vibration against `ObjectSolidFEM` and against the prototype through a `forceUserFunction`; the energy of the undamped vibration; Neo-Hooke static against the full mesh; the CPU times |
| `ffrf/ffrfSpinUpSolidTest.py` | the hyper-reduced spin-up beam (6 modes, the stretch, the modal derivatives of two modes, the snapshots of centrifugal and tip loads, 55 of 60 elements) against `ObjectSolidFEM` with `FrameMotion` |
| `ffrf/ffrfHyperReducedLinkTest.py` | a link between two joints bent by 1 rad and twisted by 0.5 rad while its frame turns by 90 degrees, against `ObjectSolidFEM` with the same joints; BestFit against Alternative |
| `python/MiniExamples/ObjectReducedSolidForces.py` | one TET4 on one modal coordinate, stiffer than linear |
