# Nonlinear reduced FFRF bodies and rotors

A design note for 1.14.x, without a plan step in revision2026c (maintainer 2026-11-25): it is planned in a later
revision plan. The package `exudyn.FEM`, the mass and stiffness matrices from `ObjectSolidFEM` (the first half of A1
below) and the decisions D1-D12 on the package are in [internals/femPackage.md](../internals/femPackage.md), the
interfaces of reduced and solid bodies in internals/superElements.md; the open FEM work of 1.14.x in the companion
[FEMredesign.md](FEMredesign.md). The note started from an external draft (2026-11-18), checked against the code of 1.13.901;
Section 0.1 lists what changed since the draft was written.

### 0.1 Fit with the plan and the code (checked 2026-11-25)

- **C0 exists.** `MarkerSuperElementRigid` has `rotationMode` BestFit, the polar decomposition of the weighted
  interface nodes, with precomputed modal matrices on `ObjectFFRFreducedOrder` (revision2026c step RG22.2.1-RG22.2.4, #3612;
  internals/superElements.md section 5). Alternative is the default on reduced bodies. What remains of C0 is the range
  study at large relative interface rotations of a nonlinearly deforming reduced body.
- **The initial stress exists** (revision2026c step RG22.1.9.2, closed): `initialStress` of the solid elements and
  `exudyn.FEM.InitialStressFromFunction`; the prestressed tangent of B-b can use it.
- **Part of B-a exists**: `LoadDistributed` with `DistributedLoadType.Centrifugal` on `MarkerBodyMass` of
  `ObjectSolidFEM`, with its analytic Jacobian (#3600). Missing are the Euler force of an angular acceleration and the
  Coriolis force of a moving frame (internals/solidTetrahedra.md section 7).
- **A1 is half done**: `FEMinterface.ComputeMassAndStiffnessMatrices(material, numberOfIntegrationPoints=0,
  lumpedMass=False)` exists (`python/exudyn/FEM/CMS.py`, #3729; internals/femPackage.md section 2): the chain
  `nonlinear.CreateSolidFEM`, `ComputeLinearizedSystem(useSparseMatrices=True)` on a temporary system, with several
  element sets and materials; `solidFEMTest.py` checks the tangent against the Abaqus stiffness of C3D4/C3D10 to
  1e-15. What remains of A1 is `prestressState`.
- **A4 changes** with D7 of internals/femPackage.md: no `meshio` or `gmsh` dependency; the importers are parsers of the module.
- **A2 and question 6**: no `pypardiso`; a factorization of Exudyn's own sparse solvers exposed to Python if the timing
  asks for it (FEMredesign.md section 8, with revision1.15 step RG5.9).
- **B-d and the Campbell diagram** stay in `CMS.py` (D8 of internals/femPackage.md: no `rotordynamics.py`); A5, C1 and C2 go to
  `exudyn.FEM.nonlinear`.
- The mesh evaluator A5, the inertial loads B-a, the stiffening B1/B2 and the reduced nonlinear force C1-C3 are not in
  the plan of revision2026c.

**Scope.** (A) Computing the reduced-order FFRF data (mass and stiffness matrix, modes, postprocessing modes) with
Exudyn's own tetrahedral elements (`ObjectSolidFEM`, `SolidTetrahedronKernel.h`) as an alternative to the NGsolve path;
(B) speed-dependent stiffening in rotordynamics (stress stiffening from centrifugal prestress), following and extending
Holzinger, Zwölfer, Trainotti, Gerstmayr; (C) general geometric nonlinearity in the reduced FFRF body: which method
families exist, what they cost, and which suit Exudyn - including an assessment of the proposed Craig-Bampton basis
with nonlinear static interface snapshots.

---

## 0  Summary

1. **With a linear mode basis the FFRF inertia terms stay exact; only the elastic force becomes nonlinear.** The seven
   inertia invariants of `ObjectFFRFreducedOrder` are derived for $\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q}$ with any constant
   $\boldsymbol{\Psi}$. If the basis stays linear (but is *enriched* by nonlinear shapes), the whole present machinery - mass
   matrix, quadratic velocity vector, markers, analytic Jacobian - is unchanged, and the only new term is the reduced
   internal force $\mathbf{f}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q})$ replacing
   $\mathbf{K}_r\mathbf{q}$. This is the key design decision; a quadratic manifold
   $\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q} + \tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$ would change every inertia term and is
   proposed only as a later research option.
2. **The reduced internal force should be evaluated by hyper-reduction (ECSW), not by stored polynomial tensors.**
   For the St. Venant-Kirchhoff law (`MaterialSolidBasic`) the reduced force is *exactly* a cubic polynomial in
   $\mathbf{q}$, but the cubic coefficient tensor grows with $m^4$ (fully symmetric: $m^4/24$ entries; 4.4 M for
   $m=100$), its pre-computation costs $O(n_\mathrm{ip}\, m^4)$, and it is restricted to SVK. The Energy-Conserving
   Sampling and Weighting method (ECSW, Farhat et al.) evaluates the exact element forces of the existing kernel on a
   small weighted subset of elements: cost independent of the mesh size, any material of the kernel (Neo-Hooke,
   Mooney-Rivlin, even plasticity with history only at the sampled points), symmetric positive tangent, energy
   conserving. Exudyn owns the element code, so the non-intrusive identification methods (STEP, ICE) bring no advantage.
3. **Speed-dependent stiffening in rotors is the linear special case of the same machinery.** The geometric stiffness
   of a prestress that is linear in the load parameters is linear in these parameters. For the inertial loads of a
   floating body these are the six products $\omega_i\omega_j$, the angular and the translational acceleration -
   twelve reduced matrices $\bar{\mathbf{K}}_{G,k} = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}_G(\boldsymbol{\sigma}_k)\boldsymbol{\Psi}$
   (the "geometric stiffening" of the Standard Input Data, Wallrapp/Schwertassek). Spin softening must *not* be added:
   the FFRF quadratic velocity terms contain it already. This generalizes $\mathbf{K}+\omega^2\mathbf{K}_g$ of Holzinger,
   Zwölfer, Trainotti et al. (2025; constant axis, $\mathbf{K}_g$ by a finite difference of external FE tangents) to an
   arbitrary angular velocity, exact tangents and Exudyn's own mesh. For large prestress, or a basis that must change with speed,
   a parametric reduced model in $\Omega^2$ (global basis from several speeds, reduced matrices interpolated) is the
   second level; the ECSW force of item 2 is the general case and contains the linear stiffening automatically when the
   static shapes of the inertial loads are in the basis.
4. **The proposed basis (CB with RBE2/RBE3, 6 relative interface modes, $n\times 6$ nonlinear static interface
   snapshots, SVD) is sound and close to established methods** (POD of nonlinear static solutions; "enforced
   displacement"/dual-mode ideas; the static part of modal derivatives). It needs four additions to work reliably:
   (a) the nonlinear part of each snapshot must be separated (mass-orthogonal projection on the linear basis) before
   the SVD, (b) snapshots with **both signs and pairs of directions**, otherwise the coupling terms $q_iq_j$ are missing
   (single-direction snapshots give only the "diagonal" modal derivatives), (c) snapshots for the **inertial loads**
   (and for the fixed-interface eigenmodes: modal derivatives), not only for the interface motion, and (d) the
   **force evaluation** (item 2) - the enriched basis alone gives nothing without a nonlinear reduced force. A real
   advantage of the snapshots over textbook modal derivatives: they contain the second-order *rigid* motion of a
   finitely rotated RBE2 interface, $(\mathbf{R}-\mathbf{I})\mathbf{r}$, which a linear rotation mode
   $\boldsymbol{\theta}\times\mathbf{r}$ gets wrong; with a Green-Lagrange strain, the linear mode produces a spurious
   stretch $\tfrac12\theta^2$ at the interface.
5. **The SolidFEM path (A) is mostly glue, and it is the enabler for (B) and (C).** `ComputeLinearizedSystem(...,
   useSparseMatrices=True)` already returns sparse $\mathbf{M}$, $\mathbf{K}$ of an `ObjectSolidFEM` in the node order of
   the `FEMinterface`; `ComputeHurtyCraigBamptonModes`, `ComputeEigenmodes`, `GetGyroscopicMatrix` and
   `ComputeCampbellDiagram` work on these matrices. Missing are a convenient function storing them in the
   `FEMinterface`, a fast C++ postprocessing-mode computation, a stateless *mesh evaluator* (forces, tangent,
   directional derivative of the tangent, element-wise projected forces for given displacements), inertial loads of a
   rotating frame in `ObjectSolidFEM`, and the open initial stress (revision2026c step RG22.1.9.2).
6. **Large relative interface rotations:** once the reduced body deforms nonlinearly, the relative rotation of the
   second interface is no longer small. `MarkerSuperElementRigid` with `rotationMode` BestFit (the polar
   decomposition of the interface nodes, Section 0.1) covers it; its range on such bodies is to be measured (C0).

**Recommended order** (details in Section 6): A1-A3 (SolidFEM matrices, modes, postprocessing modes) -> B1/B2
(geometric stiffening matrices, prestressed basis, rotor benchmarks) -> C1-C3 (basis enrichment, ECSW training,
reduced nonlinear force item) -> optional C4/C5 (exact SVK tensors as a reference; quadratic manifold).

---

## 1  What Exudyn has today

| part | where | relevant properties |
|---|---|---|
| `ObjectFFRFreducedOrder` | `definitions/itemDefsObjects.py`, `src/ImplObjects/CObjectFFRFreducedOrder.cpp` | rigid body node (Euler parameters or Tait-Bryan) + `NodeGenericODE2` with $m$ modal coordinates; constant `massMatrixReduced`, `stiffnessMatrixReduced` (applied as $\mathbf{K}_r\boldsymbol{\zeta}$, dense, line 257), `dampingMatrixReduced`; seven inertia invariants (`mPsiTildePsi`, ...); `forceUserFunction` and `massMatrixUserFunction`; analytic ODE2 Jacobian without user function (#3212); markers `MarkerSuperElementPosition/Rigid` via rows of $\boldsymbol{\Psi}$ |
| `ObjectFFRF` (full) | same files | full mesh coordinates in the floating frame, sparse mass (#3449), analytic Jacobian (#3447); "research only" (maintainer 2026-11-02) |
| `FEMinterface` | the package `python/exudyn/FEM/` (internals/femPackage.md) | mesh import (NGsolve `ImportMeshFromNGsolve` with Tet10 in C3D10 order #3528, Abaqus, Ansys); $\mathbf{M}$, $\mathbf{K}$ from these imports or from `ObjectSolidFEM` (`ComputeMassAndStiffnessMatrices`); `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes` (RBE2, RBE3; the first interface defines the frame and is removed, `excludeRigidBodyMotion`), NGsolve variants (faster), `ComputePostProcessingModes` (Python, slow) and the NGsolve variant, `GetGyroscopicMatrix`, `ComputeCampbellDiagram` (dense), `CreateTetrahedralBlockMesh`, `CreateSolidFEM` |
| `ObjectSolidTetrahedron`, `ObjectSolidFEM` | itemDefsObjects.py; `SolidTetrahedronKernel.h` | TET4/TET10, total Lagrangian; `MaterialSolidBasic` (SVK), `MaterialSolidNeoHooke`, `MaterialSolidMooneyRivlin`, J2 plasticity, Maxwell viscoelasticity, thermal expansion, mean dilatation, follower pressure; analytic tangent; consistent or lumped mass, mass = nodal mass $\otimes\,\mathbf{I}_3$; parallel element tasks; `linearKinematics`; superelement markers; the kernel functions are stateless (material, reference gradients, weights, element displacements in, forces and tangent out) |
| linearization | `exudyn.solver.ComputeLinearizedSystem(..., useSparseMatrices=True)` | sparse $\mathbf{M}$, $\mathbf{K}$, $\mathbf{D}$ of the ODE2 part *at the initial state of the system* - so a prestressed tangent is available by setting a static solution as initial state |
| initial stress | revision2026c step RG22.1.9.2 (closed) | `initialStress` of the solid elements, a stress-free configuration different from the mesh |
| interface rotation | revision2026c step RG22.2 | `MarkerSuperElementRigid` with `rotationMode` Alternative (default) or BestFit, consistent tangent operator |
| centrifugal field | `LoadDistributed` (#3600) | `Centrifugal` and `Acceleration` on the solid elements with analytic Jacobian; no Euler or Coriolis force |

Consequences: (i) everything needed to compute a nonlinear static or dynamic *reference* solution of the same mesh
exists (`ObjectSolidFEM` + superelement markers + static solver with load ramp); (ii) the reduced FFRF body has a single
point where the elastic force enters, so a nonlinear force can be added without touching the inertia part; (iii)
until a C++ item exists, the nonlinear reduced force can be prototyped through `forceUserFunction` (at the price of the
numerical, serial Jacobian).

---

## 2  Where the nonlinearity enters the reduced FFRF

### 2.1  Kinematics and equations

Body frame $b$ with origin $\mathbf{r}$ and rotation $\mathbf{A}$; mesh node positions in the body frame
$\mathbf{x} = \mathbf{X} + \mathbf{u}_f$; reduction $\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q}$ with $\boldsymbol{\Psi}\in\mathbb{R}^{n_f\times m}$.
The kinetic energy

$$
T = \tfrac12 \int_V \rho\, \dot{\mathbf{p}}^\mathrm{T}\dot{\mathbf{p}}\, dV, \qquad
\mathbf{p} = \mathbf{r} + \mathbf{A}\,(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q})
$$

gives the mass matrix and the quadratic velocity vector of `ObjectFFRFreducedOrder` exactly, for *any* constant
$\boldsymbol{\Psi}$ (Zwölfer and Gerstmayr 2021). The strain energy depends only on the deformation,
$U = U(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q})$, because it is invariant under the rigid motion $(\mathbf{r},\mathbf{A})$. Hence the
generalized elastic forces act only on the modal coordinates,

$$
\mathbf{Q}_\mathrm{el} = \begin{bmatrix} \mathbf{0} \\ \mathbf{0} \\ \mathbf{f}_r(\mathbf{q}) \end{bmatrix}, \qquad
\mathbf{f}_r(\mathbf{q}) = \frac{\partial U}{\partial \mathbf{q}} = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q}), \qquad
\mathbf{K}_r(\mathbf{q}) = \frac{\partial \mathbf{f}_r}{\partial \mathbf{q}} = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{K}_T(\boldsymbol{\Psi}\mathbf{q})\,\boldsymbol{\Psi},
$$

with the internal force $\mathbf{f}_\mathrm{int}$ and tangent $\mathbf{K}_T$ of the total-Lagrangian mesh, evaluated with the
body-frame displacements. Today: $\mathbf{f}_r = \mathbf{K}_r\mathbf{q}$ with constant $\mathbf{K}_r = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}_0\boldsymbol{\Psi}$.

**This is exact for a linear basis.** All modelling error of the nonlinear extension is then in (i) the span of
$\boldsymbol{\Psi}$ and (ii) the approximation of $\mathbf{f}_r$ (tensors, ECSW). Nothing else in the FFRF formulation
changes; the gyroscopic coupling, centrifugal softening and Coriolis terms of the elastic motion are already in the
quadratic velocity vector.

### 2.2  The St. Venant-Kirchhoff case: an exact cubic polynomial

With $\mathbf{S} = \mathbb{C}:\mathbf{E}$ and $\mathbf{E} = \tfrac12(\mathbf{H}+\mathbf{H}^\mathrm{T}+\mathbf{H}^\mathrm{T}\mathbf{H})$, $\mathbf{H}$ linear in
$\mathbf{q}$, the strain energy is a quartic polynomial and

$$
f_{r,i}(\mathbf{q}) = K^{(1)}_{ij}\,q_j + K^{(2)}_{ijk}\,q_j q_k + K^{(3)}_{ijkl}\,q_j q_k q_l ,
$$

(summation convention). Derived from the energy, $\mathbf{K}^{(3)}$ is fully symmetric. Storage and online cost:

| $m$ | $\mathbf{K}^{(2)}$ entries, $m\cdot m(m+1)/2$ | $\mathbf{K}^{(3)}$ entries, fully symmetric $\binom{m+3}{4}$ | $\mathbf{K}^{(3)}$ entries, symmetric in $j,k,l$ only |
|---|---|---|---|
| 10 | 550 | 715 | 2 200 |
| 30 | 13 950 | 40 920 | 148 800 |
| 50 | 63 750 | 292 825 | 1.1 M |
| 100 | 505 000 | 4.4 M | 17.2 M |

A force evaluation costs $O(m^4)$ with the non-symmetric storage (or $O(m^4/6)$ exploiting symmetry), the tangent the
same. Pre-computation per integration point: with $\mathbf{E}_g(\mathbf{q}) = \mathbf{B}_g\mathbf{q} + \tfrac12[\mathbf{q}^\mathrm{T}\mathbf{G}_g^{(r)}\mathbf{q}]_{r=1..6}$,
the quartic coefficients are $\sum_g w_g\,\tfrac18\, D_{rs}\, (\mathbf{G}_g^{(r)})\otimes(\mathbf{G}_g^{(s)})$, i.e. $O(m^4)$ per
point. For $10^5$ TET10 (4 points) and $m = 50$: about $2.5\cdot 10^{12}$ operations - tens of minutes in C++, hours in
numpy. This is the cost the TUM group (Rixen, Tiso, Rutzmoser, Jain) documented and why they moved to hyper-reduction
(Section 5).

For the hyperelastic laws (Neo-Hooke, Mooney-Rivlin) the reduced force is not polynomial; a cubic fit is then an
approximation of unknown range.

### 2.3  Frame, interfaces and what "small" means

* **Frame.** `ComputeHurtyCraigBamptonModes` with `excludeRigidBodyMotion=True` attaches the frame to the first
  interface (RBE2 or RBE3). For the nonlinear extension this is convenient: the nonlinear static snapshots are computed
  with interface 0 clamped, consistent with the frame. The alternative (mean-axis/Tisserand frame with free-free modes)
  minimizes the elastic displacement and is better when there is no natural reference interface (e.g., a free
  rotor disk); it requires mass-orthogonalization of every added shape against the rigid body modes.
* **Rigid interface under finite rotation.** A linear rotation mode moves the interface nodes by
  $\boldsymbol{\theta}\times\mathbf{r}$ instead of $(\mathbf{R}(\boldsymbol{\theta})-\mathbf{I})\mathbf{r}$. With linear strain this is harmless, with
  Green-Lagrange strain it gives the spurious interface strain $\mathbf{E}\approx\tfrac12\tilde{\boldsymbol{\theta}}^\mathrm{T}\tilde{\boldsymbol{\theta}}$
  (order $\theta^2$, e.g. 0.5 % strain for $\theta = 0.1$ rad, i.e. enormous spurious stress). A nonlinear model must
  therefore contain the second-order rigid interface motion - by the snapshot shapes of Section 5.4, which contain it,
  or by a quadratic correction of the interface modes.
* **Marker rotation.** `MarkerSuperElementRigid` uses a weighted linearized rotation of the interface nodes; with
  nonlinear deformation the relative rotation of interface 1 against the frame reaches the range where this is no
  longer valid. A best-fit rotation (polar decomposition of the weighted deformation gradient of the interface nodes,
  as in RBE3-type couplings of commercial codes) is a prerequisite for large relative rotations (WP C0).
* **Validity limit of any single-body FFRF reduction.** A linear (even enriched) basis $\mathbf{X}+\boldsymbol{\Psi}\mathbf{q}$
  cannot represent large rotations *inside* the body exactly; enriched bases extend the range to moderate rotations
  (typically 15-30° between the interfaces of a slender part). Beyond that: split the body (several FFRF bodies), or use
  `ObjectSolidFEM` / beams.

---

## 3  Part A - the reduced FFRF data from Exudyn's own tetrahedra

### 3.1  Goal

The chain *geometry -> mesh -> $\mathbf{M}$, $\mathbf{K}$ -> modes -> postprocessing modes -> `ObjectFFRFreducedOrder`*
without NGsolve's finite element spaces: NGsolve (or Abaqus, gmsh) only for the mesh, everything else from
`SolidTetrahedronKernel.h`. Reasons: one element code for linear and nonlinear models (the linear limit of the full
nonlinear reference is then *identical* to the reduced model's data);
materials and element options of Exudyn (TET10 with 4/5-point rules, temperature, initial stress later); the
nonlinear quantities of Parts B and C (tangent at a prestressed state, internal forces of snapshots, directional
derivatives, element-wise forces for ECSW) come from the same code and the same node order; fewer dependencies
(NGsolve wheels lag behind Python versions).

### 3.2  What already works

(The method `FEMinterface.ComputeMassAndStiffnessMatrices` wraps this chain, internals/femPackage.md section 2; the
tangent equals the Abaqus stiffness to 1e-15, `solidFEMTest.py`.)

* `nonlinear.CreateSolidFEM(mbs, fem, material)` adds the mesh in the node order of the `FEMinterface` (one `NodePoint` per mesh
  node, coordinates $x,y,z$ per node - the order of `fem.massMatrix`/`stiffnessMatrix`).
* `ComputeLinearizedSystem(mbs, useSparseMatrices=True)` returns sparse $\mathbf{M}$, $\mathbf{K}$ (and $\mathbf{D}$) of the
  ODE2 part. With `linearKinematics=True`, or at the undeformed state, $\mathbf{K} = \mathbf{K}_0$; at a static solution
  set as initial state it is the tangent $\mathbf{K}_T(\mathbf{u}_0)$ including the geometric stiffness.
* `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes` (RBE2, RBE3), `GetGyroscopicMatrix`,
  `ComputeCampbellDiagram`, `GetRigidBodyInertia` work on whatever $\mathbf{M}$, $\mathbf{K}$ the `FEMinterface` holds.
* For straight-edged elements the matrices should equal NGsolve's to rounding: TET10 stiffness (gradients linear,
  integrand quadratic) is exact with the 4-point rule, the mass is integrated exactly (item description). Differences
  only for curved NGsolve geometry (`mesh.Curve`) and in the NGsolve TET10 space (`NodalFESpace(order=2)` - to be
  checked that it is the same nodal basis).

### 3.3  What is missing (work packages A1-A5)

**A1 - matrices into the `FEMinterface`** (Python, small). Exists without `prestressState`:
`FEMinterface.ComputeMassAndStiffnessMatrices(material, numberOfIntegrationPoints=0, lumpedMass=False)`, `material`
an item, its dict or `{elementSetName: material}` - a temporary `SystemContainer` with `nonlinear.CreateSolidFEM` per
element set on shared nodes, `linearKinematics=True`, `ComputeLinearizedSystem(..., useSparseMatrices=True)`, the
matrices stored as SciPy CSR in `fem.massMatrix`, `fem.stiffnessMatrix` (#3729, internals/femPackage.md section 2).
Missing: the parameter `prestressState` (optional displacement vector or a static solution) for Part B - the
linearization at that state instead of `linearKinematics=True`.

**A2 - modes for large meshes** (measure first). `ComputeHurtyCraigBamptonModes` (scipy) factorizes $\mathbf{K}_{ii}$ with
SuperLU and computes eigenmodes with ARPACK shift-invert; the NGsolve variant is "usually much faster" (docstring). For
$10^5$-$10^6$ DOF a faster factorization is needed: either (i) the optional `pypardiso` package, (ii) Exudyn's own
sparse solvers (Eigen SparseLU, PARDISO loaded at run time - revision1.15 step RG5.9) exposed as a small Python class
(recommended in FEMredesign.md section 8; option (i) is not taken: no new dependency) with `Solve(B)` for many right-hand sides, used by the static modes and as the operator of
`eigsh` (`LinearOperator`), or (iii) a LOBPCG/subspace iteration with that factorization. Step 1 is a timing table
(50k, 200k, 500k DOF; SuperLU vs NGsolve vs PARDISO). The static modes (RBE2) need $6\,n_\mathrm{interfaces}$
solves, the modal derivatives of Part C many more - the factorization is the central cost and should be reused.

**A3 - postprocessing (stress/strain) modes in C++** (small-medium). Today `ComputePostProcessingModes` loops over
elements in Python (`class Tet4`, linear strain per element, nodal averaging) - slow and limited to the corner nodes of
TET10. `ObjectSolidFEM` already computes `StressLocal`/`StrainLocal` at mesh nodes averaged over the adjacent elements,
with `linearKinematics=True` exactly the linear modal stress. Missing is a batch function, e.g.
`ObjectSolidFEM`-level C++ helper exposed as
`mbs.ComputeSolidFEMNodalOutputs(objectNumber, displacements, outputVariableType)` that takes a matrix of
displacement fields (the columns of $\boldsymbol{\Psi}$) and returns the nodal outputs for all columns - without
setting system states $m$ times. The result goes to `fem.postProcessingModes` in the existing format (6 components
per node, the order of `StressLocal`). This also gives the stress modes of TET10 mid nodes.

**A4 - meshes without NGsolve** (optional, small). `CreateTetrahedralBlockMesh` exists; the Abaqus importer and a gmsh
`.msh` parser of the package (FEMredesign.md section 10, no `meshio` dependency) for C3D4/C3D10 with node sets from
physical groups make the whole chain NGsolve-free. Node sets for interfaces: `GetNodesOnCylinder`, `GetNodesInPlane`, ... exist and work on any mesh.

**A5 - a stateless mesh evaluator** (C++, medium; the enabler of Parts B and C). Functions on an `ObjectSolidFEM`
(or on arrays: positions, elements, material) that do *not* need a time integration:

| function | returns | used for |
|---|---|---|
| `InternalForces(u)` | $\mathbf{f}_\mathrm{int}(\mathbf{u})\in\mathbb{R}^{n_f}$ | snapshots, ECSW targets, checks |
| `TangentStiffness(u)` | sparse $\mathbf{K}_T(\mathbf{u})$ | prestressed modes, Newton of snapshot solves |
| `TangentDirectionalDerivative(u, v)` | sparse $\frac{d}{d\varepsilon}\mathbf{K}_T(\mathbf{u}+\varepsilon\mathbf{v})\big\vert_0$ | modal derivatives, geometric stiffness of a load case (Sections 4, 5) |
| `GeometricStiffness(u_stress)` | sparse $\mathbf{K}_G(\boldsymbol{\sigma}(\mathbf{u}_\mathrm{stress}))$ | linear stiffening matrices (Section 4) |
| `ProjectedElementForces(Psi, Q)` | per element $e$ and snapshot $s$: $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q}_s)\in\mathbb{R}^m$ | ECSW training matrix (Section 5.5) |
| `StrainEnergy(u)` | scalar | energy checks |

The kernel (`ElementForces`, `ReferenceData`, `StrainEnergy`) is stateless and already parallel per element task; the
directional derivative is exact by central differences of the element tangent for SVK (quadratic in $\mathbf{u}$) and
accurate to $O(\varepsilon^2)$ otherwise. The geometric stiffness of a given stress field is
$\mathbf{K}_{G,e} = \int_{V_e} (\nabla_X\mathbf{N})^\mathrm{T}\mathbf{S}\,\nabla_X\mathbf{N}\,dV\otimes\mathbf{I}_3$ - already inside the
analytic tangent of the kernel, only needs to be callable with an externally given $\mathbf{S}$ (this is also what the
initial stress revision2026c step RG22.1.9.2 needs).

### 3.4  Validation of Part A

1. $\mathbf{M}$, $\mathbf{K}$ of SolidFEM vs NGsolve on the same TET4 and TET10 mesh (straight edges): relative difference
   $<10^{-12}$; eigenfrequencies; HCB modes RBE2/RBE3 identical up to sign.
2. Stress modes vs `ComputePostProcessingModesNGsolve` (TET4 exact; TET10 mid nodes new).
3. Existing FFRF test models (`objectFFRFreducedOrderTest.py`, `...StressModesTest.py`, `NGsolveCMStutorial.py`)
   rebuilt with the SolidFEM matrices: same results within the tolerance of the test suite.
4. Timing table for A2.

---

## 4  Part B - rotordynamics: speed-dependent stiffening

### 4.1  Physics and what the FFRF already contains

For a body rotating with angular velocity $\boldsymbol{\omega}$ (body frame) the linearized elastic equations in the
rotating frame read

$$
\mathbf{M}\ddot{\mathbf{u}} + \left(\mathbf{D} + \mathbf{G}(\boldsymbol{\omega})\right)\dot{\mathbf{u}}
+ \left(\mathbf{K}_0 + \mathbf{K}_G(\boldsymbol{\sigma}_0) - \mathbf{K}_\mathrm{sp}(\boldsymbol{\omega}) + \mathbf{K}_\alpha(\dot{\boldsymbol{\omega}})\right)\mathbf{u}
= \mathbf{f}_\mathrm{cf}(\boldsymbol{\omega}) + \ldots
$$

with the gyroscopic (Coriolis) matrix $\mathbf{G}$, the **spin softening** $\mathbf{K}_\mathrm{sp} = -\int\rho\,\mathbf{N}^\mathrm{T}\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{N}\,dV$,
the centrifugal load $\mathbf{f}_\mathrm{cf}$ and the **stress stiffening** $\mathbf{K}_G(\boldsymbol{\sigma}_0)$ of the centrifugal
prestress $\boldsymbol{\sigma}_0 = O(\Omega^2)$. The reduced FFRF body contains exactly: $\mathbf{G}$, $\mathbf{K}_\mathrm{sp}$,
$\mathbf{K}_\alpha$ and $\mathbf{f}_\mathrm{cf}$ (all from the inertia invariants and the quadratic velocity vector - they
follow from the kinetic energy), but **not** $\mathbf{K}_G$, which comes from the strain energy at second order. Without
it, a rotating beam or blade softens with $\Omega$ and eventually becomes unstable - the classic spin-up failure of
linear FFRF (Kane, Ryan, Banerjee 1987). So the missing piece is $\mathbf{K}_G$ only, and spin softening must not be
added a second time (a common error when reduced matrices from a rotating-frame FE analysis, which contain
$\mathbf{K}_\mathrm{sp}$, are used in an FFRF body).

### 4.2  Level B1 - linear geometric stiffening by load-case matrices

For a prestress that is linear in a few load parameters $p_k$, $\boldsymbol{\sigma}_0 = \sum_k p_k\boldsymbol{\sigma}_k$, the geometric
stiffness is linear in the $p_k$:

$$
\bar{\mathbf{K}}(\mathbf{p}) = \bar{\mathbf{K}}_0 + \sum_k p_k\,\bar{\mathbf{K}}_{G,k}, \qquad
\bar{\mathbf{K}}_{G,k} = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}_G(\boldsymbol{\sigma}_k)\boldsymbol{\Psi}
= \boldsymbol{\Psi}^\mathrm{T}\Big(\frac{\partial\mathbf{K}_T}{\partial\mathbf{u}}\cdot\mathbf{u}_k\Big)\boldsymbol{\Psi}
$$

($\mathbf{u}_k$ the linear static response to unit load case $k$, with the clamped reference interface; for SVK the last
expression is exactly the contraction of $\mathbf{K}^{(2)}$ of Section 2.2 with $\mathbf{u}_k$). For a floating body the
inertial load cases in the body frame are

| load parameters | number | body force density |
|---|---|---|
| $\omega_1^2,\ \omega_2^2,\ \omega_3^2,\ \omega_1\omega_2,\ \omega_2\omega_3,\ \omega_1\omega_3$ | 6 | $-\rho\,\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{x}$, linear in $\boldsymbol{\omega}\otimes\boldsymbol{\omega}$ |
| angular acceleration $\dot{\omega}_i$ | 3 | $-\rho\,\dot{\tilde{\boldsymbol{\omega}}}\mathbf{x}$ |
| translational acceleration of the frame incl. gravity $a_i$ | 3 | $-\rho\,\mathbf{a}$ |
| optional: interface forces/torques of interface $j$ | 6 per interface | nodal loads (RBE2/RBE3 distribution) |

These are the "geometric stiffening" terms of Wallrapp and Schwertassek (1991), stored in the Standard Input Data
(SID, Wallrapp 1994) and used by SIMPACK; Banerjee and Dickens (1990) derived the equivalent "motion stiffness" from
12 sets of inertia forces and 9 sets of inertia couples. In the FFRF object: $\bar{\mathbf{K}}(\mathbf{p})\,\mathbf{q}$ with $\mathbf{p}$ evaluated from the rigid body node -
$\boldsymbol{\omega}$ exactly; $\dot{\boldsymbol{\omega}}$ and $\mathbf{a}$ either in the residual with their Jacobian w.r.t. the
accelerations (they couple into the mass matrix: $\partial(\bar{\mathbf{K}}_{G,k}\mathbf{q})/\partial\ddot{\mathbf{q}}_\mathrm{rigid}$) or,
more simply, from the previous step. For rotors the six $\omega_i\omega_j$ matrices are what matters; the acceleration
terms matter for spin-up of slender blades and for high translational accelerations.

Properties: cheap (12 matrices $m\times m$), exact to first order in the prestress, consistent with the existing
basis; the energy is not exactly conserved for varying speed (velocity-dependent stiffness), which is accepted in
practice. The basis should contain the static shapes $\mathbf{u}_k$ of the dominant load cases (at least the centrifugal
ones), otherwise the centrifugal deformation itself is not represented (inertia relief / static correction modes).

### 4.3  Level B2 - prestressed and parametric reduced models

When the prestress is large (soft or thin-walled disks, blades, large $\Omega$) or the mode shapes change with speed
(coupled disk-blade modes), the linear stiffening is not sufficient:

1. Nonlinear static solution $\mathbf{u}_0(\Omega_s)$ under the centrifugal load in the rotating frame (follower body
   force: its Jacobian is the spin softening) for a set of speeds $\Omega_s$, $s = 1\ldots S$.
2. Tangent *without* spin softening: $\mathbf{K}_s = \mathbf{K}_T(\mathbf{u}_0(\Omega_s))$ (material + geometric; the FFRF
   adds the softening).
3. CB modes of $(\mathbf{M}, \mathbf{K}_s)$ per speed; a global basis by SVD of all of them together with the static
   shapes $\mathbf{u}_0(\Omega_s)$ (the "global basis" approach of parametric reduction; for strongly changing bases,
   interpolation on the Grassmann manifold, Amsallem-Farhat - not needed for most rotors).
4. Reduced stiffness per speed $\bar{\mathbf{K}}_s = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}_s\boldsymbol{\Psi}$ and a fit in $\Omega^2$,
   $\bar{\mathbf{K}}(\Omega) = \bar{\mathbf{K}}_0 + \Omega^2\bar{\mathbf{K}}_1 + \Omega^4\bar{\mathbf{K}}_2$ (linear prestress gives exactly
   $\bar{\mathbf{K}}_2 = \mathbf{0}$; the size of $\bar{\mathbf{K}}_2$ measures the nonlinearity), or piecewise interpolation.
5. Reference configuration: either the undeformed mesh with $\mathbf{u}_0$ as a basis vector (the static deformation
   then appears as a modal coordinate and the inertia invariants stay those of the mesh) - recommended -, or the
   deformed mesh $\mathbf{X}+\mathbf{u}_0(\Omega_\mathrm{nominal})$ as reference for a rotor at nearly constant speed.

$\Omega$ is the spin about the rotor axis from the rigid body node; for a general $\boldsymbol{\omega}$ the fit uses the
$\omega_i\omega_j$ of 4.2. Level B2 reduces to B1 for small prestress.

### 4.4  Level B3 - the general case

With the nonlinear ECSW force of Part C and the static centrifugal shapes in the basis, stress stiffening (and its
nonlinearity in $\Omega$) appears automatically: the centrifugal load drives the coordinates of the centrifugal shapes,
and the coupling term $\mathbf{K}^{(2)}(\mathbf{q}_\mathrm{cf},\cdot)$ is exactly $\bar{\mathbf{K}}_{G}$. No interpolation, valid for
varying speed, energy consistent. Higher cost than B1/B2; the right choice when the rotor is also deformed by other
large loads.

### 4.5  The speed-dependent stiffness of Holzinger, Zwölfer, Trainotti et al. (2025)

The paper of Holzinger, Zwölfer, Trainotti et al. (Multibody System Dynamics 68 (2026) 223-247, online 2025) makes
the stiffness of the reduced FFRF body depend on the rotational speed (not on the excitation frequency):

$$
\mathbf{K}_\mathrm{aug}(\omega) = \mathbf{K} + \omega^2\mathbf{K}_g, \qquad
\mathbf{K}_g = \frac{\mathbf{K}_T(\omega_0) - \mathbf{K}}{\omega_0^2},
$$

with the tangent $\mathbf{K}_T(\omega_0)$ of a geometrically nonlinear static analysis at a reference speed $\omega_0$
(upper end of the speed range), exported from an external FE code; Hurty-Craig-Bampton basis computed once at
$\omega = 0$ (11-20 modes), $\mathbf{K}_g$ projected on it; the spin-softening part of the tangent (mass-like) found small
and dropped; FFRF inertia terms kept; constant rotation axis; validated against fully nonlinear transient FE (two-disk
rotor, thick disk rotor, three-bladed rotor). Named limitations: constant axis, sensitivity to $\omega_0$ not studied,
small prestrain, basis not speed dependent.

How the proposal relates and extends it:

* **B1 is the exact-tangent version of the same idea.** The finite-difference $\mathbf{K}_g$ tends, for
  $\omega_0\to 0$, to the geometric stiffness of the *linear* unit centrifugal prestress,
  $\mathbf{K}_G(\boldsymbol{\sigma}_{\omega^2})$ (Wallrapp-Schwertassek); for finite $\omega_0$ it is a secant that contains the
  nonlinearity of the prestress up to $\omega_0$ (and possibly part of the spin softening, depending on what the FE
  code puts into $\mathbf{K}_T$). Both variants can be offered: exact derivative (default) and secant at $\omega_0$ (B2
  with one speed).
* **Arbitrary angular velocity:** the six matrices of $\omega_i\omega_j$ instead of one axis; plus the acceleration
  terms for spin-up.
* **No external FE code:** the prestress, the tangent and the projection from `ObjectSolidFEM` (A5, B-a), on the same
  mesh and node order as the reduced body; spin softening excluded by construction (linearization with
  $\boldsymbol{\omega} = 0$), consistent with the FFRF inertia terms.
* **Basis:** the static centrifugal shapes added to the HCB basis; speed-dependent bases (B2) where needed - the
  future work the paper names.
* **First benchmark of Part B:** reproduce the three examples of the paper with the Exudyn chain.

### 4.6  What is needed in Exudyn for Part B

* **B-a, inertial loads of a moving frame in `ObjectSolidFEM`** (C++, medium; the centrifugal field exists as
  `LoadDistributed` with `Centrifugal`, #3600 - missing are the Euler and the Coriolis force): parameters for a static or dynamic
  solution in a rotating/accelerated frame, e.g. `frameAngularVelocity` $\boldsymbol{\omega}$, `frameAngularAcceleration`
  $\dot{\boldsymbol{\omega}}$, `frameAcceleration` $\mathbf{a}$: body force $-\rho(\mathbf{a}+\dot{\tilde{\boldsymbol{\omega}}}\mathbf{x}+\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{x})$
  on the current positions and, for dynamics, the Coriolis term $-2\rho\tilde{\boldsymbol{\omega}}\dot{\mathbf{x}}$; Jacobians are
  the nodal mass matrix $\otimes(\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}+\dot{\tilde{\boldsymbol{\omega}}})$ and
  $\otimes\,2\tilde{\boldsymbol{\omega}}$ (the element mass is "nodal mass $\otimes\mathbf{I}_3$", so this is cheap). This gives the
  centrifugal static solutions of B2 and a full-order rotating reference model (Campbell diagram of the full
  prestressed mesh with `ComputeODE2Eigenvalues(computeComplexEigenvalues=True)` - currently dense only).
  *Prototype without C++:* `LoadForceVector` per node with a load user function $m_i\,\Omega^2 r_i$ (lumped mass, no
  follower Jacobian).
* **B-b, initial stress / prestressed tangent**: available by setting the static solution as initial state and
  `ComputeLinearizedSystem`; revision2026c step RG22.1.9.2 (initial stress) generalizes it; the spin softening of B-a must be switched off
  for this linearization (set $\boldsymbol{\omega} = 0$ after the static solve).
* **B-c, geometric stiffness matrices** of unit load cases: A5 `TangentDirectionalDerivative` or `GeometricStiffness`,
  projected; Python function `FEMinterface.ComputeGeometricStiffeningMatrices(loadCases=['omegaSquared', 'angularAcceleration', 'acceleration'], interfaces=None)`.
* **B-d, speed-dependent reduced stiffness in the FFRF body**: $\bar{\mathbf{K}}(\mathbf{p})\mathbf{q}$ with the Jacobian
  terms w.r.t. $\mathbf{q}$ and the rigid body velocities; either new parameters of `ObjectFFRFreducedOrder`
  (`geometricStiffnessMatrices`, list of $m\times m$, and the load case types), or the separate item of 5.5 with the
  rigid body node as a second node. Prototype via `forceUserFunction`.
* **Campbell diagram of the reduced model with stiffening**: `ComputeCampbellDiagram` works on $\mathbf{M}$, $\mathbf{K}$,
  $\mathbf{G}$ of the mesh; a reduced version with $\bar{\mathbf{K}}(\Omega)$, or simply `ComputeODE2Eigenvalues` of the
  rotating reduced system at several speeds.

### 4.7  Validation of Part B

1. **Spin-up beam** (Kane, Ryan, Banerjee 1987; also Simo-Vu-Quoc): cantilever on a hub, spin-up to $\Omega = 6$ rad/s
   in 15 s: linear FFRF wrong (tip deflection diverges), B1 and B3 vs `ObjectBeamGeometricallyExact`, ANCF and the full
   `ObjectSolidFEM` on a driven hub.
2. **Rotating blade / disk**: eigenfrequency vs $\Omega$ (Southwell relation $\omega^2(\Omega) = \omega_0^2 + S\,\Omega^2$),
   reduced B1/B2 vs prestressed full mesh (B-a) eigenanalysis.
3. **Rotor with disk on bearings** (as in the Holzinger et al. paper): Campbell diagram with and without stress
   stiffening; unbalance response; full SolidFEM reference in the rotating frame.
4. **No double counting**: a model whose $\bar{\mathbf{K}}_G$ is zero (rigid rotor limit, or $\Omega = 0$) reproduces the
   present FFRF results exactly.

---

## 5  Part C - general geometric nonlinearity in the reduced FFRF body

### 5.1  Two independent questions

Every method answers two questions, which are best kept apart:

1. **Which subspace (or manifold)?** - linear basis, linear basis enriched by nonlinear shapes, or a curved manifold.
2. **How is the reduced internal force evaluated?** - stored polynomial tensors, a fitted polynomial, or the element
   forces on a sampled subset (hyper-reduction).

### 5.2  Method families

| family | subspace / manifold | reduced force | pre-processing | run time | intrusive | notes for Exudyn |
|---|---|---|---|---|---|---|
| polynomial tensors (exact for SVK) | linear $\boldsymbol{\Psi}$ | $\mathbf{K}^{(1)}, \mathbf{K}^{(2)}, \mathbf{K}^{(3)}$ | $O(n_\mathrm{ip} m^4)$ | $O(m^4)$ | yes | exact for SVK only; good reference for $m\le 30$ |
| STEP (Muravyov-Rizzi) | linear | cubic fit from $O(m^3)$ prescribed-displacement force evaluations | $O(m^3)$ full force evaluations | $O(m^4)$ | no | made for closed commercial codes; no advantage here |
| ICE / implicit condensation (Hollkamp-Gordon) | linear, membrane condensed implicitly | cubic fit from static *load* cases | many nonlinear static solves | $O(m^4)$ | no | needs load scaling; expansion of membrane displacement separately |
| enforced displacement, dual modes (Kuether/Allen; Mignolet) | linear + "dual" membrane shapes from static snapshots | STEP-type fit | static solves | $O(m^4)$ | no | the closest relative of the proposed snapshot basis |
| modal derivatives (Idelsohn-Cardona; Tiso; Wu-Tiso for FFRF) | $\boldsymbol{\Psi}$ + $\boldsymbol{\theta}_{ij}$ as extra vectors (linear) | any | one solve per pair $(i,j)$ | depends on force method | yes | static MDs need $\mathbf{K}^{-1}$ and $\partial\mathbf{K}/\partial\mathbf{u}$ - A5 provides both |
| quadratic manifold (Jain, Tiso, Rutzmoser, Rixen) | $\boldsymbol{\Psi}\mathbf{q}+\tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$ | ECSW or tensors | MDs | small $m$, but configuration-dependent inertia | yes | changes all FFRF inertia terms (Section 5.7) |
| POD of nonlinear snapshots | linear, problem-specific | any | full static/dynamic runs | depends | yes/no | Exudyn can produce the snapshots with `ObjectSolidFEM` |
| hyper-reduction: ECSW (Farhat, Avery, Chapman, Cortial), DEIM | - | element forces on sampled elements | NNLS training on snapshots | $O(\lvert\tilde{E}\rvert\cdot m)$ force, $O(\lvert\tilde{E}\rvert\cdot m^2)$ tangent | yes | **recommended**: reuses the kernel, any material, energy conserving |
| spectral submanifolds (Haller, Jain; DPIM Vizzaccaro-Opreni-Touzé) | invariant manifold of a mode pair | polynomial reduced dynamics | high-order parametrisation | very small | yes | autonomous structural dynamics; coupling to large rigid motion / joints not established; outlook |

Recommendation: **linear basis enriched by nonlinear shapes (5.3, 5.4) + ECSW force (5.5)**, with the exact cubic
tensors as a test reference for small $m$ (5.6). This keeps the FFRF inertia machinery and supports all materials of
the kernel.

### 5.3  Enrichment by modal derivatives

Static modal derivative of the shapes $\boldsymbol{\psi}_i$, $\boldsymbol{\psi}_j$ (interface DOF clamped, as for the
fixed-interface modes):

$$
\mathbf{K}_0\,\boldsymbol{\theta}_{ij} = -\,\frac{\partial \mathbf{K}_T}{\partial \mathbf{u}}\Big\vert_{\mathbf{0}}\cdot\boldsymbol{\psi}_j\;\boldsymbol{\psi}_i
= -\,\frac{d}{d\varepsilon}\mathbf{K}_T(\varepsilon\boldsymbol{\psi}_j)\Big\vert_{\varepsilon=0}\boldsymbol{\psi}_i , \qquad \boldsymbol{\theta}_{ij}=\boldsymbol{\theta}_{ji}.
$$

Cost: one sparse directional derivative and one back-substitution with the factorization of $\mathbf{K}_{ii}$ per pair;
$m(m+1)/2$ candidates, of which only a few are kept (weighting by the modal amplitudes expected, Tiso's
frequency-based selection, or a POD of the $\boldsymbol{\theta}_{ij}$ scaled by $q_i^\mathrm{max}q_j^\mathrm{max}$). For the CB
static interface modes of one non-reference interface (6 shapes) these are 21 vectors. The MDs are the second-order
term of the static response: $\mathbf{u}(\mathbf{q}) = \boldsymbol{\Psi}\mathbf{q} + \tfrac12\theta_{ij}q_iq_j + O(q^3)$ for the
membrane/axial "slaving" of bending, which is the dominant nonlinear effect of slender parts.

For **solid (tetrahedral) meshes** this matters more than for beams or shells: Vizzaccaro et al. (2020) showed that a
cubic fit on the bending modes of a 3D solid mesh converges very slowly and depends on Poisson's ratio, because
bending couples to many high-frequency thickness modes; one static modal derivative per mode pair captures this
coupling (equivalent to a static condensation). For an Exudyn TET10 body, MDs (or the snapshots of 5.4, which contain
them) are therefore not optional. Wu and Tiso (2016) used vibration modes + MDs in a (planar) FFRF with Craig-Bampton
coupling and stored cubic tensors; Wu et al. (2019) a 3D mean-axis variant with Rubin substructuring - the direct
templates of this part.

### 5.4  Assessment of the proposed snapshot basis

Proposal: Craig-Bampton with RBE2/RBE3 interfaces; for two interfaces: 6 rigid body modes, 6 linear relative
interface modes, $n\times 6$ nonlinear modes from static solutions with nominal interface displacements applied in
$n = 1, 2$ steps; possibly reduced by SVD.

In Exudyn's FFRF the 6 rigid body modes are the frame (interface 0 clamped), so the basis is
$\boldsymbol{\Psi} = [\boldsymbol{\Phi}_c,\ \boldsymbol{\Phi}_n,\ \boldsymbol{\Phi}_\mathrm{nl}]$ with the 6 static constraint modes
$\boldsymbol{\Phi}_c$ of interface 1, the fixed-interface eigenmodes $\boldsymbol{\Phi}_n$ (still needed for the dynamics) and
the nonlinear shapes $\boldsymbol{\Phi}_\mathrm{nl}$. Assessment:

* **Sound and established.** Nonlinear static solutions under the loads that occur, projected and compressed by SVD,
  are the POD/"static snapshot" or "enforced displacement" idea; for small amplitude a snapshot of direction $d$ is
  $\mathbf{u}(a\mathbf{e}_d) = a\boldsymbol{\phi}_{c,d} + \tfrac12a^2\boldsymbol{\theta}_{dd} + O(a^3)$, so it contains the diagonal
  modal derivatives *plus* the higher-order content at the amplitude actually used, and - see 2.3 - the exact
  second-order rigid motion of the interface (with a nonlinear RBE2 prescription). This last point is a genuine
  advantage over textbook MDs.
* **Remove the linear part before the SVD.** Snapshots are dominated by their linear part. Use the nonlinear residual
  $\mathbf{r} = \mathbf{u} - \boldsymbol{\Psi}_\mathrm{lin}(\boldsymbol{\Psi}_\mathrm{lin}^\mathrm{T}\mathbf{M}\boldsymbol{\Psi}_\mathrm{lin})^{-1}\boldsymbol{\Psi}_\mathrm{lin}^\mathrm{T}\mathbf{M}\mathbf{u}$,
  scale each $\mathbf{r}$ by its amplitude (e.g. divide by $a^2$, so that small- and large-amplitude snapshots weigh
  similarly), then a mass-weighted SVD ($\mathbf{M}^{1/2}$ or the Cholesky factor of $\boldsymbol{\Psi}$-space) with a relative
  singular value tolerance ($10^{-3}\ldots10^{-4}$).
* **Both signs and pairs.** Quadratic effects are even in $a$, cubic odd: use $\pm a_1, \pm a_2$. Single-direction
  snapshots give only $\boldsymbol{\theta}_{dd}$; the coupling (e.g. bending in $y$ and $z$, bending and torsion) needs the
  15 pairs of directions (or the MDs $\boldsymbol{\theta}_{ij}$ from 5.3, which are cheaper than pair snapshots).
  Practical count for two interfaces: 6 directions $\times$ 4 amplitudes + 15 pairs $\times$ 4 sign combinations at
  one amplitude = 84 static nonlinear solves, each a few Newton steps of `ObjectSolidFEM` - minutes for $10^5$ DOF.
* **Other load paths.** Interface motion is not the only source of deformation. Distributed loads (inertial loads -
  Section 4 -, gravity, pressure) and the dynamics of the fixed-interface eigenmodes create shapes that the interface
  snapshots do not contain. Add: static (linear and nonlinear) responses to the 12 inertial unit loads, the MDs of the
  dominant eigenmodes, and optionally POD snapshots of a representative full `ObjectSolidFEM` simulation.
* **Amplitude of the snapshots.** The "nominal deformation" should be the largest one expected (and a fraction of it);
  a basis trained at small amplitude extrapolates poorly. Scaling by expected interface forces (load control) is an
  alternative to displacement control for interfaces whose motion is not known a priori.
* **Number of DOF and stiffness.** The nonlinear shapes are membrane/axial shapes with high frequency. Implicit
  integration (generalized-$\alpha$) handles this; explicit solvers would need tiny steps. If this becomes a problem:
  the quadratic manifold (5.7) slaves these coordinates.
* **The enriched basis alone changes nothing** as long as the force is $\mathbf{K}_r\mathbf{q}$ (the nonlinear shapes would
  just be stiff extra modes). The nonlinear force (5.5) is the essential part.

Prescribing the nonlinear RBE2 motion in a snapshot solve with existing items: interface 0 nodes fixed
(`CoordinateConstraint`s or a spherical joint per node), interface 1 nodes prescribed as
$\mathbf{u}_i = \mathbf{t} + (\mathbf{R}(\boldsymbol{\theta})-\mathbf{I})(\mathbf{X}_i-\mathbf{X}_c)$ via coordinate constraints with offsets,
ramped by the static solver's load steps (or a small Python Newton on the A5 evaluator). RBE3 (weighted averaging)
needs `MarkerSuperElementRigid` + `JointGeneric` with prescribed offset - valid only within the range of the
linearized marker rotation (C0).

### 5.5  Hyper-reduced internal force: ECSW

Approximation of the reduced force by a weighted sum over a subset $\tilde{E}$ of elements:

$$
\mathbf{f}_r(\mathbf{q}) = \sum_{e\in E} \boldsymbol{\Psi}_e^\mathrm{T}\,\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q})
\;\approx\; \tilde{\mathbf{f}}_r(\mathbf{q}) = \sum_{e\in\tilde{E}} \xi_e\,\boldsymbol{\Psi}_e^\mathrm{T}\,\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q}),
\qquad \xi_e > 0,
$$

$\boldsymbol{\Psi}_e$ the rows of $\boldsymbol{\Psi}$ of the element's nodes ($30\times m$ for TET10). Training on $N_s$ snapshots
$\mathbf{q}_s$ (projections of the static and dynamic training solutions): the columns of
$\mathbf{G}\in\mathbb{R}^{(N_s m)\times n_e}$ are $\mathbf{G}_{(s),e} = \boldsymbol{\Psi}_e^\mathrm{T}\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q}_s)$, the target
$\mathbf{b} = \mathbf{G}\mathbf{1}$; the weights solve the sparse non-negative least-squares problem

$$
\min_{\boldsymbol{\xi}\ge 0}\ \lVert\boldsymbol{\xi}\rVert_0 \quad\text{s.t.}\quad \lVert\mathbf{G}\boldsymbol{\xi}-\mathbf{b}\rVert_2 \le \tau\lVert\mathbf{b}\rVert_2,
$$

approximately by the Lawson-Hanson active-set NNLS stopped at the tolerance $\tau$ ($10^{-2}\ldots10^{-4}$); typically
a few hundred elements for $m\approx 20\ldots 50$. Properties: the tangent
$\sum\xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_{T,e}\boldsymbol{\Psi}_e$ is symmetric and positive definite wherever the element
tangents are; the reduced system is Lagrangian (it derives from the weighted energy) - no spurious energy, important
for long FFRF simulations; any material of the kernel (with history only at the sampled elements); temperature
fields per sampled element. Memory of $\mathbf{G}$: $N_s m\, n_e$ doubles (e.g. $100\cdot 30\cdot 10^5 = 3\cdot10^8$, 2.4 GB) -
train on a candidate subset (random or mesh-coarsened) or build columns on demand inside the NNLS.

Online cost per force evaluation: $\lvert\tilde{E}\rvert$ element evaluations (TET10, 4 points) plus $30m$ per element for
the projection; per tangent $\lvert\tilde{E}\rvert\,(30\cdot30\cdot m + 30\,m^2)$ - for 300 elements and $m = 30$ about
1 M and 16 M flops: fine for modified Newton, comparable to the present FFRF terms.

**Item design (to decide, Section 7).** Since $\mathbf{f}_r$ depends only on the modal coordinates, the cleanest
realization is a separate object acting on the `NodeGenericODE2` of the FFRF body (objects can share nodes, as
`ObjectSolidFEM` does): e.g. `ObjectReducedSolidForces` with the modal node, the sampled elements (connectivity,
reference positions), their weights, the element rows $\boldsymbol{\Psi}_e$, the material, and an option to subtract
$\mathbf{K}^{(1)}\mathbf{q}$ (so that `stiffnessMatrixReduced` of the FFRF object keeps the exact linear part and the new item
adds only the nonlinear correction - this also makes the ECSW error vanish for small deformation). It is usable for a
reduced nonlinear body without frame (fixed base structures) as well. The alternative is new optional parameters of
`ObjectFFRFreducedOrder` - less modular, but one object. Prototype first in Python through `forceUserFunction`.

### 5.6  Exact cubic tensors as reference (optional)

For SVK and $m\le 30$ the tensors of 2.2 are affordable and give the *exact* reduced force for a given basis - the
reference to separate the ECSW error from the basis error. Pre-computation in C++ with the A5 evaluator per
integration point (or numerically by STEP-like directional derivatives: $\mathbf{K}^{(2)}$ from
$\boldsymbol{\Psi}^\mathrm{T}\,\partial\mathbf{K}_T/\partial\mathbf{u}\cdot\boldsymbol{\psi}_j\,\boldsymbol{\Psi}$, $m$ directional derivatives;
$\mathbf{K}^{(3)}$ from second differences). Not recommended as the production path.

### 5.7  Quadratic manifold in the FFRF (research option)

$\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q} + \tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$ with the MDs $\boldsymbol{\Theta}$ keeps only $m$
coordinates and removes the stiff membrane coordinates, but $\partial\mathbf{u}_f/\partial\mathbf{q} = \boldsymbol{\Psi}+\boldsymbol{\Theta}\mathbf{q}$
makes the elastic mass matrix, all couplings to the frame and the quadratic velocity vector configuration dependent:
new invariants $\boldsymbol{\Phi}_t^\mathrm{T}\mathbf{M}\boldsymbol{\Theta}$, $\tilde{\mathbf{X}}^\mathrm{T}\mathbf{M}\boldsymbol{\Theta}$,
$\tilde{\boldsymbol{\Psi}}^\mathrm{T}\mathbf{M}\boldsymbol{\Theta}$, $\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}\boldsymbol{\Theta}$ ($m^3$) and
$\boldsymbol{\Theta}^\mathrm{T}\mathbf{M}\boldsymbol{\Theta}$ ($m^4$), plus convective terms $\dot{\mathbf{q}}^\mathrm{T}\boldsymbol{\Theta}\dot{\mathbf{q}}$.
Some authors drop the inertia of the quadratic part (only valid when the slaved membrane motion is slow). This is a
research topic of its own (a new object); only after the linear-enriched approach has been evaluated.

### 5.8  State of practice

Commercial multibody codes use (i) linear-in-load geometric stiffening (SID, SIMPACK), (ii) snapshot-based
"nonlinear flexible bodies" (SIMPACK with Abaqus nonlinear static load steps; matrices and modes stored per
snapshot), or (iii) full nonlinear FE inside the multibody code (Adams MaxFlex). No mainstream code documents reduced
bodies with polynomial or hyper-reduced internal forces; these remain academic (Wu/Tiso, AMfe, SSMTool, MORFE). A
reduced FFRF body with ECSW forces on its own tetrahedra would be a distinctive feature of Exudyn. Spectral
submanifolds and direct parametrisation (Haller, Jain; Touzé, Vizzaccaro, Opreni) give excellent backbone and forced
response curves, also for rotating structures about a centrifugal equilibrium (Martin et al. 2023), but no work
couples them to a floating frame with large rigid motion - useful as offline validation, not as the engine.

### 5.9  Validation of Part C

1. **Large-deflection cantilever** (TET10 block, tip force, static and dynamic): reduced model with linear basis
   (fails beyond a few % deflection), + MDs, + snapshots, each with exact tensors (SVK) and ECSW, vs full
   `ObjectSolidFEM` and `ObjectBeamGeometricallyExact`; error vs. tip deflection / length; CPU time.
2. **Two-interface link in a mechanism** (flexible connecting rod of a slider-crank, or a four-bar link at high load):
   RBE2 interfaces, reduced model vs full `ObjectSolidFEM` with the same joints; relative interface rotations up to
   the range of C0.
3. **Energy test**: undamped free vibration from a large initial deformation, energy drift of ECSW vs exact tensors.
4. **Jacobian test**: analytic vs `numericalJacobian`.
5. **Material**: Neo-Hooke with ECSW (no tensor reference) vs full model.

---

## 6  Work packages for the implementation (Claude Code agent)

Effort: S (< 1 day of agent work), M (a few days), L (a week or more), each including tests and the item/function
documentation. Every package ends with a test model in `python/TestModels` and, where useful, an example.

| WP | content | depends on | effort | output |
|---|---|---|---|---|
| **A1** | `prestressState` of `FEMinterface.ComputeMassAndStiffnessMatrices(...)` (the method exists, #3729): the linearization at a given or static state | - | S | test: the tangent at a static state against the system Jacobian; frequencies of a prestressed plate |
| **A2** | timing study of mode computation; reusable sparse factorization (`pypardiso` optional or Exudyn's sparse solver exposed) for static modes, eigenmodes, MDs | A1 | M | timing table in the design doc; faster `ComputeHurtyCraigBamptonModes` |
| **A3** | C++ batch nodal outputs of `ObjectSolidFEM` for a matrix of displacement fields; `FEMinterface.ComputePostProcessingModesSolidFEM` | A1 | S-M | test vs `ComputePostProcessingModesNGsolve`; TET10 mid nodes |
| A4 | gmsh `.msh` parser of the module, C3D4/C3D10 with node sets (no new dependency) | - | S | NGsolve-free example |
| **A5** | mesh evaluator: internal forces, tangent, directional derivative of the tangent, geometric stiffness of a given stress, projected element forces, strain energy, for given displacement vectors | A1 | M | unit tests vs finite differences and vs the system Jacobian |
| C0 | range study of `rotationMode` BestFit (exists, revision2026c step RG22.2) at large relative interface rotations of a nonlinear reduced body | C3 | S | the range of relative interface rotation |
| **B-a** | the Euler and Coriolis forces of a moving frame in `ObjectSolidFEM` with Jacobians (centrifugal and translational acceleration exist: `LoadDistributed`) | - | S-M | rotating disk test vs analytic (thin disk stress), Southwell test |
| **B1** | geometric stiffening matrices of the 12 inertial load cases (+ optional interface loads); speed-dependent reduced stiffness in the FFRF body (prototype `forceUserFunction`, then C++) | A1, A5 | M | spin-up beam; rotating blade frequencies |
| B2 | prestressed parametric reduced model in $\Omega^2$ (global basis, fit), helper in `FEMinterface` | B-a, B1 | M | rotor Campbell diagram with stiffening vs full mesh |
| **C1** | basis enrichment: modal derivatives (A5 + factorization), nonlinear static interface snapshots (RBE2 exact rigid prescription; RBE3 via marker), inertial-load snapshots, projection and mass-weighted SVD | A5, (C0) | M | basis quality: projection error of full nonlinear solutions |
| **C2** | ECSW training: projected element forces, NNLS (Lawson-Hanson with tolerance; candidate subsets for large meshes) | A5, C1 | M | weights, sampled elements; error vs tolerance |
| **C3** | C++ item for the hyper-reduced reduced force on the modal node (or extension of `ObjectFFRFreducedOrder`), analytic Jacobian, nonlinear part only (linear part stays in `stiffnessMatrixReduced`), optionally the B1 stiffening | C2 | L | cantilever, two-interface link, energy test |
| C4 | exact SVK tensors $\mathbf{K}^{(2)}, \mathbf{K}^{(3)}$ for $m\le 30$ as reference | A5 | M | separates ECSW error from basis error |
| C5 | quadratic manifold FFRF (new object with configuration-dependent inertia) | C1-C3 evaluated | L+ | research |

Suggested sequence (A1 without `prestressState` exists): A1 -> A5 -> A3 -> B-a -> B1 (first visible result: spin-up beam, rotor stiffening) -> C1 -> C2 ->
C3 -> C0 (the range of BestFit, once the link tests reach large relative rotations) -> B2, C4 as needed. A prototype of the whole Part C
chain in Python (A5 functions through the system Jacobian/residual, `forceUserFunction`, `scipy.optimize.nnls`) on a
small mesh is worth doing before C3, to fix the basis and training strategy on measured errors.

---

## 7  Open decisions for the maintainer

1. **Item design for the nonlinear reduced force:** separate item on the modal node (modular, also usable without frame)
   vs new parameters of `ObjectFFRFreducedOrder` (one object, more parameters). Recommendation: separate item.
2. **Frame:** keep the interface-attached frame of the HCB functions as the default for nonlinear models; support the
   mean-axis frame (free-free modes) for free rotors/disks?
3. **Linear part:** keep $\bar{\mathbf{K}}_0$ exact in `stiffnessMatrixReduced` and hyper-reduce only the nonlinear
   remainder (recommended), or hyper-reduce the full force.
4. **Accelerations in the geometric stiffening (B1):** implicit (Jacobian w.r.t. accelerations) or lagged from the
   previous step; or only $\boldsymbol{\omega}$ in a first version.
5. **Scope of materials in the reduced force:** SVK and the hyperelastic laws first; plasticity/viscoelasticity with
   history at sampled elements later (basis questions dominate there).
6. **Fast factorization:** decided by D7 of internals/femPackage.md: no `pypardiso`; Exudyn's sparse solvers exposed to
   Python if the timing of A2 asks for it (revision1.15 step RG5.9).
7. **Naming:** e.g. `ObjectReducedSolidForces` / `ObjectFFRFnonlinearForces`; `FEMinterface` function names.

---

## 8  References

Marked * : bibliographic data seen only in search results (not on a fetched page) - check before citing.

**Rotordynamics and the FFRF (Innsbruck/TUM)**
- Holzinger S., Zwölfer A., Trainotti F., ..., Gerstmayr J.: The floating frame of reference formulation for rotordynamics applications: limitations and practical solutions. Multibody System Dynamics 68 (2026) 223-247. doi:10.1007/s11044-025-10126-5
- Trainotti F., Zwölfer A., Westphal J., Rixen D.J.: Rotordynamics continuum finite element formulations from a structural and multibody dynamics perspective. IMAC-XLII (2024), Springer, 95-107. doi:10.1007/978-3-031-68901-7_13
- Zwölfer A., Gerstmayr J.: The nodal-based floating frame of reference formulation with modal reduction. Acta Mechanica (2021). doi:10.1007/s00707-020-02886-2
- Zwölfer A., Gerstmayr J.: A concise nodal-based derivation of the floating frame of reference formulation for displacement-based solid finite elements. Multibody System Dynamics 49 (2020) 291-313. doi:10.1007/s11044-019-09716-x
- Zwölfer A., Gerstmayr J.: A unified framework for corotational flexible multibody system dynamics formulations. Journal of Structural Dynamics (2023). doi:10.25518/2684-6500.145
- Genta G., Silvagni M.: Three-dimensional FEM rotordynamics and the so-called centrifugal softening of rotors. Memorie Accad. Sci. Torino 36 (2012) 3-25.

**Geometric stiffening**
- Wallrapp O., Schwertassek R.: Representation of geometric stiffening in multibody system simulation. IJNME 32 (1991) 1833-1850. doi:10.1002/nme.1620320818
- Wallrapp O.: Standardization of flexible body modeling in multibody system codes, Part I: Definition of standard input data. Mech. Struct. Mach. 22 (1994). doi:10.1080/08905459408905214
- Banerjee A.K., Dickens J.M.: Dynamics of an arbitrary flexible body in large rotation and translation. J. Guid. Control Dyn. 13 (1990) 221-227. doi:10.2514/3.20540
- Kane T.R., Ryan R.R., Banerjee A.K.: Dynamics of a cantilever beam attached to a moving base. J. Guid. Control Dyn. 10 (1987) 139-151. *
- Mayo J., Domínguez J., Shabana A.A.: Geometrically nonlinear formulations of beams in flexible multibody dynamics. J. Vib. Acoust. 117 (1995) 501-509. *
- Kurstak E., Wilber R., D'Souza K.: Parametric reduced order models for bladed disks with mistuning and varying operational speed. J. Eng. Gas Turbines Power (2019). doi:10.1115/1.4041204
- Sternchüss A., Balmès E.: Reduction of multistage disk models: application to an industrial rotor. J. Eng. Gas Turbines Power (2009). *
- Amsallem D., Farhat C.: Interpolation method for adapting reduced-order models and application to aeroelasticity. AIAA J. 46 (2008) 1803-1813. doi:10.2514/1.35374

**Modal derivatives, quadratic manifold, hyper-reduction**
- Idelsohn S.R., Cardona A.: A load-dependent basis for reduced nonlinear structural dynamics. Comput. Struct. 20 (1985) 203-210. doi:10.1016/0045-7949(85)90069-0
- Slaats P.M.A., de Jongh J., Sauren A.A.H.J.: Model reduction tools for nonlinear structural dynamics. Comput. Struct. 54 (1995) 1155-1171. *
- Wu L., Tiso P.: Nonlinear model order reduction for flexible multibody dynamics: a modal derivatives approach. Multibody System Dynamics 36 (2016) 405-425. doi:10.1007/s11044-015-9476-5
- Wu L., Tiso P., Tatsis K., Chatzi E., van Keulen F.: A modal derivatives enhanced Rubin substructuring method for geometrically nonlinear multibody systems. Multibody System Dynamics 45 (2019) 57-85. doi:10.1007/s11044-018-09644-2
- Wenneker F., Tiso P.: A substructuring method for geometrically nonlinear structures. IMAC-XXXII (2014), Dynamics of Coupled Structures Vol. 1. *
- Jain S., Tiso P., Rutzmoser J.B., Rixen D.J.: A quadratic manifold for model order reduction of nonlinear structural dynamics. Comput. Struct. 188 (2017) 80-94. doi:10.1016/j.compstruc.2017.04.005
- Rutzmoser J.B., Rixen D.J., Tiso P., Jain S.: Generalization of quadratic manifolds for reduced order modeling of nonlinear structural dynamics. Comput. Struct. 192 (2017) 196-209. doi:10.1016/j.compstruc.2017.06.003
- Rutzmoser J.B.: Model order reduction for nonlinear structural dynamics - simulation-free approaches. PhD thesis, TU München (2018). *
- Farhat C., Avery P., Chapman T., Cortial J.: Dimensional reduction of nonlinear finite element dynamic models with finite rotations and energy-based mesh sampling and weighting for computational efficiency. IJNME 98 (2014) 625-662. *
- Farhat C., Chapman T., Avery P.: Structure-preserving, stability, and accuracy properties of the energy-conserving sampling and weighting method for the hyper reduction of nonlinear finite element dynamic models. IJNME 102 (2015). *
- Jain S., Tiso P.: Hyper-reduction over nonlinear manifolds for large nonlinear mechanical systems. J. Comput. Nonlinear Dyn. (2019). doi:10.1115/1.4043450
- Tiso P., Rixen D.J.: Discrete empirical interpolation method for finite element structural dynamics. IMAC-XXXI (2013) 203-212. doi:10.1007/978-1-4614-6570-6_18
- Lerch C., Meyer C., Rixen D.J., Lohmann B.: Simulation-free model reduction approaches for geometric-nonlinear and linear-visco-elastic mechanical systems. LNACM 102 (2024) 189-208. doi:10.1007/978-3-031-36143-2_10

**Non-intrusive methods**
- Mignolet M.P., Przekop A., Rizzi S.A., Spottswood S.M.: A review of indirect/non-intrusive reduced order modeling of nonlinear geometric structures. J. Sound Vib. 332 (2013) 2437-2460. doi:10.1016/j.jsv.2012.10.017
- Muravyov A.A., Rizzi S.A.: Determination of nonlinear stiffness with application to random vibration of geometrically nonlinear structures. Comput. Struct. 81 (2003) 1513-1523. doi:10.1016/S0045-7949(03)00145-7
- Hollkamp J.J., Gordon R.W.: Reduced-order models for nonlinear response prediction: implicit condensation and expansion. J. Sound Vib. 318 (2008) 1139-1153. doi:10.1016/j.jsv.2008.04.035
- Kuether R.J., Deaner B.J., Hollkamp J.J., Allen M.S.: Evaluation of geometrically nonlinear reduced-order models with nonlinear normal modes. AIAA J. 53 (2015). doi:10.2514/1.J053838
- Kim K., Radu A.G., Wang X.Q., Mignolet M.P.: Nonlinear reduced order modeling of isotropic and functionally graded plates. Int. J. Non-Linear Mech. 49 (2013) 100-110. doi:10.1016/j.ijnonlinmec.2012.07.008
- Vizzaccaro A., Givois A., Longobardi P., Shen Y., Deü J.-F., Salles L., Touzé C., Thomas O.: Non-intrusive reduced order modelling for the dynamics of geometrically nonlinear flat structures using three-dimensional finite elements. Comput. Mech. 66 (2020) 1293-1319. doi:10.1007/s00466-020-01902-5
- Karamooz Mahdiabadi M., Tiso P., Brandt A., Rixen D.J.: A non-intrusive model-order reduction of geometrically nonlinear structural dynamics using modal derivatives. Mech. Syst. Signal Process. 147 (2021) 107126. doi:10.1016/j.ymssp.2020.107126

**Invariant manifolds**
- Jain S., Haller G.: How to compute invariant manifolds and their reduced dynamics in high-dimensional finite-element models. Nonlinear Dyn. (2022). doi:10.1007/s11071-021-06957-4
- Opreni A., Vizzaccaro A., Touzé C., Frangi A.: High-order direct parametrisation of invariant manifolds for model order reduction of finite element structures. Nonlinear Dyn. 111 (2023) 5401-5447. doi:10.1007/s11071-022-07978-3
- Martin A., Opreni A., Vizzaccaro A., Debeurre M., Salles L., Frangi A., Thomas O., Touzé C.: Reduced-order modeling of geometrically nonlinear rotating structures using the direct parametrisation of invariant manifolds. JTCAM (2023). doi:10.46298/jtcam.10430
- Touzé C., Vizzaccaro A., Thomas O.: Model order reduction methods for geometrically nonlinear structures: a review of nonlinear techniques. Nonlinear Dyn. (2021). doi:10.1007/s11071-021-06693-9

**Superelements and nonlinear flexible bodies**
- Cardona A.: Superelements modelling in flexible multibody dynamics. Multibody System Dynamics 4 (2000) 245-266. doi:10.1023/A:1009875930232
- Brüls O., Duysinx P., Golinval J.-C.: The global modal parameterization for non-linear model-order reduction in flexible multibody dynamics. IJNME 69 (2007) 948-977. doi:10.1002/nme.1795
- Géradin M.: Dynamics of a flexible body: a two-field formulation. Multibody System Dynamics 54 (2022) 1-29. doi:10.1007/s11044-021-09801-0
- Antunes A.M., Zwölfer A., Verelst D.R., Riva R., Haselbach P.U., Kim T.: Load application in wind turbine blades modelled as reduced-order multibody structures in the floating frame of reference formulation. Wind Energy Science 11 (2026) 3193-3212. doi:10.5194/wes-11-3193-2026
- Gözcü O., Barlas E., Dou S.: A correction method for large deflections of cantilever beams with a modal approach. Wind Energy Science 8 (2023) 109-124. doi:10.5194/wes-8-109-2023
