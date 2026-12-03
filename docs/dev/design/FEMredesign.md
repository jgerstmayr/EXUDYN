# The FEM package: what is open for 1.14.x

A design note of the work on `exudyn.FEM` planned for 1.14.x in a later revision plan. The package as built - its
modules, the mixins of `FEMinterface`, the rules of the dependencies, the material arguments, the matrices from
`ObjectSolidFEM`, the weights of TET10 interfaces, the two ways to add a reduced body, the decisions D1-D12 - is in
[internals/femPackage.md](../internals/femPackage.md). Companions: [nonlinearFFRF.md](nonlinearFFRF.md) (nonlinear
reduced bodies and rotors), [materials.md](materials.md), [internals/surfaces.md](../internals/surfaces.md) (the surfaces),
internals/superElements.md and internals/solidTetrahedra.md.

## 1. Performance hot spots in Python

| function | today | proposal |
|---|---|---|
| `ComputePostProcessingModes` | Tet4: loop over elements and modes, `_Tet4`, a multiprocessing pool; Tet10: all modes at once (`_Tet10NodalStrainModes`) | C++ (section 6.1) |
| `_SolidElementsSurface` | the faces counted by their sorted nodes in a Python loop over the elements | one C++ face hashing with `VolumeToSurfaceElements` (section 6.2) |
| `GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInCube`, `GetNodesOnCylinder`, `GetNodesOnCircle` | loop over all nodes | one numpy expression each |
| `GetNodeWeightsFromSurfaceAreas` | loop over all triangles | vectorized |
| RBE3 in `ComputeHurtyCraigBamptonModes` | dense SVD per interface | sparse constraint rows (section 2) |

## 2. Hurty-Craig-Bampton

- **Sparse RBE3**: the averaging conditions as 6 sparse constraint rows per interface, C u = r, static modes from the
  saddle-point system [[K, C^T], [C, 0]] - no dense SVD, any interface size; the same machinery for `FlexibleIE` with
  more rows per interface.
- **One factorization**: `factorized` (static modes) and `eigsh` with a shift (eigenmodes) factorize K_ii separately;
  one factorization, passed to `eigsh` as `OPinv`, serves both (section 8).
- **Repeatable results**: `eigsh` with a fixed start vector `v0`.
- **Code size**: about 440 lines with the modes of all computation modes; split into helpers per mode (constraint
  matrix, static modes, fixed-interface modes, assembly of the basis).
- **The interface dicts** of `GetInterface` as the input of `ComputeHurtyCraigBamptonModes`, besides
  `boundaryNodesList`/`boundaryNodesWeights` (section 9, node lists).

## 3. Gyroscopic matrix and Campbell diagram

`ComputeCampbellDiagram` builds dense first-order matrices (limit about 5000 unknowns) and is not tested. Proposal: a
reduced version (projection on a mode basis, dense eigenproblem of size 2m), mode tracking by MAC between speeds, a
test against the analytic splitting of a disk rotor; `GetGyroscopicMatrix` checked for `np.dot` on sparse matrices.

## 4. The reduced body and the data of the FEMinterface

- `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder(...)` and `mbs.CreateFFRFReducedOrderObject(...)` overlap
  with different arguments. `CreateFFRFReducedOrderObject` is the recommended function; the interface class holds the
  data and its `AddObjectFFRFreducedOrder` calls the same code with the same argument names.
- `nodes` is a dict of node types, but every function requires exactly one `'Position'` set: documented as the only
  type, checked where the mesh is set.
- Sets: `nodeSets`, `elementSets`, and new `surfaceSets` - faces as `[element, face]` rows, the form of
  `GetSolidElementFaces` and of `pressureFaces` of `ObjectSolidFEM` - for pressures, ties and interfaces;
  `GetNodeSet(name)` and set operations.
- `metaData`: units (SI), the source file, the material per element set.
- One file for a reduced body: mesh, sets, modes, reduced matrices, stress modes.
- `CreateLinearFEMObjectGenericODE2` stays; its relation to `ObjectSolidFEM(linearKinematics=True)` documented.
- `CMSObjectComputeNorm` extended to `ObjectSolidFEM`.

## 5. Materials

`KirchhoffMaterial` is deprecated in 1.14.x with expiry 2031 once the material items cover its uses, in particular the
several regions of the NGsolve import (D5); no rename, which would give users a third name for one class.

## 6. C++ functionality

### 6.1 Postprocessing (stress and strain) modes

`ObjectSolidFEM` computes `StressLocal` and `StrainLocal` at the mesh nodes, each element evaluated at the node and
averaged over the elements of the node (internals/solidTetrahedra.md, section 4); with `linearKinematics=True` this is
the linear modal stress, also at the TET10 mid nodes. Missing is the batch for a matrix of displacement fields without
setting the system state m times. Proposal: a stateless function on the element kernel,

```python
modes = exudyn.cUtilities.SolidMeshNodalOutputs(positions, elements, displacementFields, material,
                                                outputVariableType=exu.OutputVariableType.StressLocal)
# positions n x 3, elements e x 4 or e x 10 (C3D4/C3D10), displacementFields 3n x m; returns n x 6 x m
```

with `material` a material item or its dict; parallel over modes. It replaces the Python postprocessing, `_Tet4` and the
pool; checked against `ComputePostProcessingModesNGsolve` (TET4 exact, TET10 at the corners).

### 6.2 Surface extraction and node weights

```python
surface = exudyn.cUtilities.SolidMeshSurface(elements)   #faces of one element only, by hashing the sorted corners
weights = exudyn.cUtilities.SurfaceNodeWeights(positions, faces, nodeList)   #the weights of internals/femPackage.md section 3
```

One implementation for `VolumeToSurfaceElements` and `_SolidElementsSurface`, outward by the element orientation; it
also gives the `[element, face]` rows and connected surface patches (cylindrical bores as interface candidates), the
surface of the solid mesh for the surface markers.

## 7. Independence from NGsolve

| task | with NGsolve | without NGsolve |
|---|---|---|
| geometry and mesh | `netgen.occ`, `ngs.Mesh` | `CreateTetrahedralBlockMesh` and further structured meshes (section 12); Abaqus and Ansys files |
| boundary node sets | NGsolve boundary names | geometric selection, Abaqus `*Nset`/`*Surface` (section 10), surface patches (section 6.2) |
| M, K | `ImportMeshFromNGsolve` | `ComputeMassAndStiffnessMatrices` |
| eigenmodes, HCB | NGsolve variants (faster) | the SciPy path; section 8 |
| postprocessing modes | `ComputePostProcessingModesNGsolve` | Python, C++ (section 6.1) |

NGsolve stays the fast path for those who have it; tests run both paths on the same mesh where NGsolve is installed.
`NGsolveCMStutorial.py` and `CMSexampleCourse.py` get a sister example without NGsolve.

## 8. The factorization (D7)

pypardiso would serve one purpose: a faster sparse factorization of K_ii for the static modes and the shift-invert
eigen solve of large meshes (10^5-10^6 coordinates), where SciPy's SuperLU fills in; it brings the `mkl` package
(several hundred MB) as a dependency. Exudyn already loads MKL PARDISO at run time when the user has installed MKL
(`src/Linalg/PardisoMKL.cpp`, `exu.special.solver.PardisoInfo()`, internals/sparseSolvers.md section 3), and has
Eigen's SparseLU. **Recommendation:** no pypardiso; first a timing table (SuperLU, NGsolve, Exudyn's sparse solvers on
50k, 200k, 500k coordinates); if the factorization dominates, a small factorization class of Exudyn's sparse solvers
exposed to Python (`Factorize(K)`, `Solve(B)` for many right-hand sides), used for the static modes and as `OPinv` of
`eigsh`, with revision1.15 step RG5.9.

## 9. Unification of the interface

New functions follow these conventions at once; old names get an alias with a deprecation only where the gain is clear:

| topic | today | convention |
|---|---|---|
| capitalization | `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes`, `InternalComputePostprocessingMode` | "Eigenmodes", "PostProcessing" |
| geometric names | `GetNodesInCube(pMin, pMax)` takes a box | `GetNodesInBox`, the old name kept |
| materials | `youngsModulus, poissonsRatio, density`, `materials` dicts, `KirchhoffMaterial` | `material=` everywhere (section 5) |
| reference frame | `positionRef`, `rotationMatrixRef`, `referencePosition` | `referencePosition`, `referenceRotationMatrix`, `initialVelocity`, `initialAngularVelocity` as the `mbs.Create...` functions |
| node lists | `boundaryNodesList` and `boundaryNodesWeights` in parallel | the interface dicts of `GetInterface` |
| results | stored in the object, returned by some functions | stored and returned |
| verbose | `verbose`, `verboseMode`, `timerTreshold` | `verbose` only |
| errors | differently formatted `ValueError`s | `"FEMinterface.Method: ..."` |

## 10. Imports and exports (D7, D10)

| source | works | missing |
|---|---|---|
| Abaqus `.inp` (`ImportFromAbaqusInputFile`) | nodes and **one** `*Element` block of C3D4, C3D10 (+H, MH, HS), C3D8(R), C3D20(R) of one part; surface triangles | several blocks and types; `*Nset`, `*Elset` (with `generate`), `*Surface`; several instances with `*Assembly` transformations; `*Include`; C3D6/C3D15; `*Material`/`*Elastic`/`*Density` as material items |
| Abaqus matrices | `*MATRIX OUTPUT, FORMAT=COORDINATE` | the DOF mapping with constrained nodes or rotational DOFs |
| Ansys (text exports, MMF) | nodes, elements, matrices with DOF mapping | `.cdb` archive; named selections as node sets |
| NGsolve | nodes, TET4/TET10, sets per material, boundary node sets, matrices | - |

Proposal: parsers of the package, no package added (D7): the Abaqus parser completed (blocks, sets, surfaces, assembly
transformations, `*Include`, materials as material items per element set); the Ansys `.cdb` blocks `NBLOCK`/`EBLOCK`
and the components; gmsh `.msh` version 4 ASCII (nodes, tetrahedra, physical groups as sets) and Matrix Market through
`scipy.io.mmread`. Each format is then a parser of its own to maintain; formats beyond these (Nastran bulk, MED, binary
formats) are left to the user's own conversion, e.g. to Abaqus `.inp`.

**VTU export** (D10): an option, not planned. It first needs the decision what is exported: only the `FEMinterface`
(mesh, sets, modes, stress modes), or simulation results of `ObjectFFRFreducedOrder`/`ObjectSolidFEM` from the solution
- a question of Exudyn's results, not of the FEM package.

## 11. Ties

1. **Merge coincident nodes** (`fem.MergeCoincidentNodes(tolerance)`, merging two `FEMinterface` meshes): parts meshed
   separately with matching faces become one mesh.
2. **Surface tie of non-matching meshes** (as Abaqus `*TIE`): each node of the slave surface projected onto the master
   faces, u_s = sum_k N_k(xi_s, eta_s) u_{m,k}; on the matrices before the reduction by u = T u~, K~ = T^T K T, or on
   `ObjectSolidFEM` with existing items (`MarkerSuperElementPosition` with the weights N_k, a spherical joint or a
   spring-damper per node), a C++ connector only when measured necessary.

## 12. Further extensions

| extension | content | file |
|---|---|---|
| modal tools | MAC, effective modal mass and participation factors, mass-orthogonality check, static check of a reduced model against the full matrices | CMS.py |
| modal damping | reduced damping from damping ratios per mode | CMS.py |
| fixed-base reduced superelements | CMS without floating frame for foundations and housings | CMS.py |
| interface reduction | for large or many interfaces | CMS.py |
| structured meshes | cylinder/tube, extrusion and revolution of a triangulation, TET4 to TET10, refinement | mesh.py |
| mesh checks | inverted and degenerate elements, unused and duplicate nodes, connected components, as a check function returning True/False with `verbose` | mesh.py |
| hexahedra, wedges | import and surface; elements when `ObjectSolidHexahedron` exists | mesh.py, nonlinear.py |
| thermal | thermal load cases of reduced bodies; temperature fields once the heat equation exists (materials.md) | CMS.py, nonlinear.py |
| units | `fem.ScaleGeometry(factor)` for mm-t-s meshes | FEMcore.py |
| load distribution | nodal loads from a pressure on a surface set, modal loads | mesh.py, CMS.py |
| rotordynamics | the reduced Campbell diagram (section 3), stress stiffening (nonlinearFFRF.md, part B) | CMS.py |

## 13. Free-interface reduction: inertia relief, Herting, Rubin, the mean-axis frame

Users name these as the component mode synthesis features of commercial codes that Exudyn lacks (maintainer
2026-11-30). Today `ComputeHurtyCraigBamptonModes` gives fixed-interface modes with RBE2/RBE3/FlexibleIE/PolynomialIE
static modes, the frame attached to interface 0 (`excludeRigidBodyMotion=True`), and `ComputeEigenmodes` gives
free-free modes. Not considered: the **global boundary coordinate formulation** (GBCF) - its coordinates are the global
poses of the interfaces, the frame is built from them, so it is a new C++ superelement with its own kinematics and
Jacobians, beside `ObjectFFRFreducedOrder`; far from the present code and from the plan.

### 13.1 What changes where

`ObjectFFRFreducedOrder` computes the full FFRF mass matrix and quadratic velocity vector of any basis
$\boldsymbol{\Psi}$ (the terms with $\mathbf{M}_{\Phi_t\Psi}$, $\mathbf{M}_{\tilde x\Psi}$, ... of its page), and
`CreateFFRFReducedOrderObject` projects them in Python. The only requirement on the basis is that it contains no rigid
body motion (the mass matrix would be singular). Therefore:

- **inertia relief, Herting and Rubin are a mode computation only** - `CMS.py`, no change of the C++ object;
- **the mean-axis frame is a property of the basis**, not of the object: the linearized Tisserand (Buckens) conditions
  $\boldsymbol{\Phi}_r^T\mathbf{M}\boldsymbol{\Psi} = \mathbf{0}$ are linear in the modal coordinates, so a basis that
  fulfills them keeps them for every $\boldsymbol{\zeta}$, and the object needs nothing else. The span of the six rigid
  body modes does not depend on the point they rotate about, so the condition does not depend on the origin of the
  frame either; with the origin at the centre of mass ($\boldsymbol{\chi}_u = \mathbf{0}$) the translation decouples
  from the rotation in addition. With such a basis $\mathbf{M}_{\Phi_t\Psi} = \mathbf{0}$ and the constant part of
  $\mathbf{M}_{rf}$ vanishes - the coupling is small, as the user remark says; the object computes these zeros as it
  computes every term (skipping them is an optimization, not needed). Only the exact (nonlinear) Tisserand frame, whose
  angular momentum condition has a part quadratic in $\boldsymbol{\zeta}$, would need constraints in the object; it is
  not proposed.
- **the frame is no longer at an interface**: no point of the body is fixed in the mean-axis frame, so joints act on
  `MarkerSuperElementRigid` (RBE3-like weights, exists) at the interfaces, not on the reference node. The examples
  with `excludeRigidBodyMotion=True` attach joints to the frame node; a free-interface example shows the difference.

### 13.2 The modes

With the rigid body modes $\boldsymbol{\Phi}_r$ ($n \times 6$, from the node positions; or from `ComputeEigenmodes`)
the mass-orthogonal projector $\mathbf{P} = \mathbf{I} - \mathbf{M}\boldsymbol{\Phi}_r(\boldsymbol{\Phi}_r^T\mathbf{M}
\boldsymbol{\Phi}_r)^{-1}\boldsymbol{\Phi}_r^T$ removes from a load the part balanced by the rigid body inertia, and
$\mathbf{P}^T$ removes the rigid motion from a displacement ($\boldsymbol{\Phi}_r^T\mathbf{M}\mathbf{P}^T = \mathbf{0}$).
$\mathbf{G}_e$ is the flexibility of the body with a statically determinate support; the result does not depend on
the choice of the support, so interface 0 clamped - the support the HCB code already builds, RBE2 or RBE3 - serves.

| basis | content | span |
|---|---|---|
| inertia relief | $\boldsymbol{\Psi}_{ir} = \mathbf{P}^T\mathbf{G}_e\mathbf{P}\mathbf{F}$ for load vectors $\mathbf{F}$ | static response of a free body |
| Herting | free-interface modes $\boldsymbol{\Phi}_n$ plus $\boldsymbol{\Psi}_{ir}$ for the interface loads | $[\boldsymbol{\Phi}_n,\ \boldsymbol{\Psi}_{ir}]$ |
| Rubin | $\boldsymbol{\Phi}_n$ plus residual attachment modes $\mathbf{G}_{res}\mathbf{F}_b$, $\mathbf{G}_{res} = \mathbf{P}^T\mathbf{G}_e\mathbf{P} - \boldsymbol{\Phi}_n\boldsymbol{\Lambda}_n^{-1}\boldsymbol{\Phi}_n^T$ | the same as Herting |

(The remark writes $\mathbf{P}\mathbf{G}_e\mathbf{P}^T$ for Rubin and $\mathbf{P}^T\mathbf{G}_e\mathbf{P}$ for inertia
relief; with one definition of $\mathbf{P}$ both are $\mathbf{P}^T\mathbf{G}_e\mathbf{P}$, the elastic flexibility of
the free body.)

The two bases span the same space: the residual attachment modes differ from the inertia-relief attachment modes by
$\boldsymbol{\Phi}_n\boldsymbol{\Lambda}_n^{-1}\boldsymbol{\Phi}_n^T\mathbf{F}_b$, which lies in the span of
$\boldsymbol{\Phi}_n$. Herting and Rubin differ in their coordinates (the interface displacements $\mathbf{u}_b$ or
modal amplitudes) and, for MacNeal, in neglecting the residual inertia in the reduced mass matrix. Exudyn projects the
full $\mathbf{M}$ and $\mathbf{K}$ with the basis and connects at the interfaces by markers, not by $\mathbf{u}_b$ as
coordinates, so **one computation gives both**: the reduced model of a span is the same, whatever its coordinates.
MacNeal's approximation would only lose accuracy here. The transformation to $\mathbf{u}_b$ as coordinates matters for
the assembly of substructures by coordinates, which Exudyn does by joints; it is not proposed.

Every mode of the table is mass-orthogonal to $\boldsymbol{\Phi}_r$ (the free modes by construction, the static ones
by $\mathbf{P}^T$), so these bases give the mean-axis frame of 13.1 at once.

### 13.3 Proposal

- `ComputeInertiaReliefModes(loadVectors, support=...)`: the static modes of given loads of a free body - unit loads at
  nodes, interface wrenches, gravity, a centrifugal field (the static correction modes of nonlinearFFRF.md section 4.2,
  the "inertia relief" remark there); appended to `modeBasis` or returned.
- A computation mode `HCBstaticModeSelection.FreeInterface` (name open) of `ComputeHurtyCraigBamptonModes`, or a
  function `ComputeFreeInterfaceModes(boundaryNodesList, nEigenModes, ...)`: the free-free modes
  $\boldsymbol{\Phi}_n$ without the six rigid ones, plus the inertia-relief modes of the six unit wrenches of every
  interface, distributed by the RBE2/RBE3/FlexibleIE weights of the interface (`GetInterface`), so that the interfaces
  are the same objects as in the HCB modes; then mass-orthonormalized (an eigenproblem of the reduced matrices, as
  for the HCB basis), which also sorts out a dependent mode. The sparse machinery of section 2 (constraint rows,
  one factorization of the supported $\mathbf{K}$, `eigsh` with a shift) serves both; about 150 lines.
- `CreateFFRFReducedOrderObject` with the frame origin at the centre of mass on request (shifting the reference
  position), and a check `fem.CheckMeanAxisConditions()` ($\|\boldsymbol{\Phi}_r^T\mathbf{M}\boldsymbol{\Psi}\|$ relative
  to the norms), which also documents the frame of any basis.
- Tests: the free-free frequencies of a beam against the analytic values; a body with two interfaces, its frequencies
  with HCB and with the free-interface basis against the full FEM model, free and with the interfaces in joints (the
  free-interface methods converge slower for interfaces held by joints, the fixed-interface ones for free
  interfaces - the documentation of the choice); the linear momentum of the elastic part zero in a simulation with
  the mean-axis frame.
- Documentation: the CMS theory section gets the frame (interface-attached or mean-axis) and the two families of
  bases, and when to choose which.

Open for the decision: one function or a computation mode of the HCB function; the name; whether the inertia relief
modes for given load vectors come first, as the smallest part with the most uses (gravity, centrifugal load).

## 14. Summary for the later plan

C++ postprocessing modes (6.1) and surface (6.2); vectorized node selection and weights (1); sparse RBE3, one
factorization, repeatable `eigsh`, the interface dicts as input (2); the factorization of Exudyn's solvers (8); the
Abaqus, Ansys and gmsh parsers (10); ties (11); the extensions of 12; the unification of 9; the reduced Campbell
diagram (3); `CreateFFRFReducedOrderObject` and the interface class, the data of the `FEMinterface` (4); the
deprecation of `KirchhoffMaterial` (5); the NGsolve-free examples (7); the free-interface bases and the
mean-axis frame, decision pending (13); nonlinearFFRF.md.
