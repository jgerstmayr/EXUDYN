# FEM: the open design of exudyn.FEM, reduced and solid bodies

A design note of the work on `exudyn.FEM`, on reduced bodies (`ObjectFFRFreducedOrder`) and on the solid
elements (`ObjectSolidFEM`): the linear component mode synthesis chain, mesh sources, free-interface bases,
rotordynamics with stress stiffening, and geometrically nonlinear reduced bodies. It gives each feature its method,
what it builds on, its function interface, and a triage. What is built is described in the internals pages:
- [internals/femPackage.md](../internals/femPackage.md): the package, the mixins of `FEMmodel`, decisions D1-D12;
- [internals/superElements.md](../internals/superElements.md): the markers of reduced and solid bodies, BestFit;
- [internals/interfaceElements.md](../internals/interfaceElements.md): FlexibleIE, PolynomialIE, `GetInterface`, the
  interface joint and spring-damper;
- [internals/solidElements.md](../internals/solidElements.md): the element kernel;
- [internals/surfaces.md](../internals/surfaces.md): the surface markers;
- [internals/materials.md](../internals/materials.md): the material items;
- [internals/sparseSolvers.md](../internals/sparseSolvers.md): `exudyn.solver.SparseFactorization`;
- [internals/reducedStiffening.md](../internals/reducedStiffening.md): the stiffening of reduced bodies (tier 3);
- [internals/reducedNonlinear.md](../internals/reducedNonlinear.md): the geometrically nonlinear reduced body (tier 4).

The analysis of nonlinear dynamics (bifurcation diagrams, Lyapunov exponents, continuation) is a separate note,
[nonlinearDynamicsTools.md](nonlinearDynamicsTools.md). The modal tools on matrices (MAC, effective masses, modal
damping, mode tracking) and the rotordynamics of any model are in `exudyn.analysis`
([internals/analysisPackage.md](../internals/analysisPackage.md)).

**Tiers 1 and 2 are built** (RG15.3.3 and RG15.7, closed 2026-12-13): the functions live in the class `FEMmodel`;
`FEMinterface` is its deprecated subclass with the old names and arguments, removed in 2031. Sections 2 and 3 say
per work package what was built and where it deviates from the plan; the details and the measurements are in the log
of revision 1.15 (anchors `rg15-7-...`). What is left of them is listed at the end of section 3. Tiers 3 and 4 are
built (RG16.15 to RG16.17); sections 5 and 6 keep what is open of them. In this note `fem` is a `FEMmodel`.

---

## 0. Summary and triage

**Decisions of the maintainer (2026-12-05):**
- The linear CMS chain comes first: the functions users run should be fast, robust and alike.
- The matrices are the seam between the paths (section 1.2).
- The analysis of nonlinear dynamics stays in its own note.
- The tiers are ordered by dependency and value, not tied to a release.

**Decisions of the maintainer (2026-12-07):**
- `FEMinterface` is deprecated as a whole, not function by function. The new class is `FEMmodel`, and `FEMinterface`
  is its subclass with the old signatures (L0).
- Deprecations last four years: `FEMinterface` is deprecated since 1.15 and removed in 2031 (CODING_STYLE.md §10.5,
  DECISIONS.md D20).

| tier | features | builds on | paths | state |
|---|---|---|---|---|
| **1. Linear CMS chain** | L0 the class `FEMmodel`, `FEMinterface` its deprecated subclass; L1 HCB on interface dicts, sparse and with one factorization; L2 vectorized node selection and weights; L3 stress modes in C++; L4 one surface extraction; L5 the data of the `FEMmodel`; L6 one function for the reduced body; L7 NGsolve as a backend; L8 PARDISO as a backend; L9 modal tools and a tested Campbell diagram; L10 (merged into L0); L11 the deprecation of `KirchhoffMaterial` | CMS.py, mesh.py, the element kernel | all | built (RG15.3.3, RG15.7) |
| **2. Sources, substructures, free interfaces** | S1 the Abaqus parser completed; S2 gmsh, Ansys `.cdb`, Matrix Market; S3 NGsolve-free sister examples; S4 merged meshes and ties; S5 free-interface bases and the mean-axis frame; S6 mesh tools | L1, L4, L5 | all | built (RG15.7), S6 in part; S7 built by RG15.11 |
| **3. Rotordynamics** | R0 mesh evaluator; R1 tangent at a prestressed state; R2 Euler and Coriolis loads of a moving frame; R3 geometric stiffening matrices; R4 the stiffening in the reduced body; R5 reduced Campbell diagram; R6 parametric prestressed models | L1, L8, S5, the element kernel (R0, `MeshEvaluator`) | SolidFEM kernel only | built (RG16.15, RG16.16) |
| **4. Nonlinear reduced bodies** | N1 enriched basis (modal derivatives, snapshots); N2 ECSW training of the whole force, streamed; N3 the item of the hyper-reduced force, the interface markers; N4 the range of BestFit; N5 exact SVK tensors; N6 quadratic manifold (not planned) | R0, L8 | SolidFEM kernel only | built (RG16.17) |

---

## 1. The paths and the seam

### 1.1 The paths

| path | mesh | matrices | modes | stress modes | body |
|---|---|---|---|---|---|
| **native** (own or imported mesh) | `CreateBlockMesh`, `CreateExtrudedMesh`, `CreateCylinderMesh`, `CreateRotorMesh`; `ImportFromAbaqusInputFile`, `ImportFromGmsh`, `ImportFromAnsysArchive`, the Ansys text exports | imported (Abaqus, Ansys, Matrix Market) or `ComputeMassAndStiffnessMatrices(material)` from the element kernel | `ComputeEigenmodes`, `ComputeEigenmodesWithBoundaryNodes`, `ComputeHurtyCraigBamptonModes`, `ComputeInertiaReliefModes`, `ComputeFreeInterfaceModes`; the factorization by `backend` (`'native'` SuperLU, `'pardiso'`, `'ngsolve'`) | `ComputePostProcessingModes` (C++, `exudyn.cFEM.MeshNodalOutputs`) | `mbs.CreateFFRFReducedOrderObject`, `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder`, `CreateLinearFEMObjectGenericODE2` |
| **NGsolve** | `ImportMeshFromNGsolve` (boundary node sets from the boundary names, the materials per region) | from NGsolve's bilinear forms | the same functions, `backend='ngsolve'` for the factorization | `ComputePostProcessingModes(..., backend='ngsolve')` | the same; `CreateNonlinearFEMObjectGenericODE2NGsolve` (nonlinear, user function, D6) |
| **SolidFEM** | any `FEMmodel` with solid elements | the kernel, as above | the same | none of its own | `nonlinear.CreateSolidFEM`, `CreateSolidElementsFromFEM`, `InitialStressFromFunction` |

### 1.2 The seam: the `FEMmodel` with its matrices

Every path ends in the same data, and every function after it takes only the `FEMmodel`:

```
mesh source                          the seam (FEMmodel)                             path-independent functions
-------------------------            -----------------------------------------       ----------------------------------
CreateBlockMesh, S6  -->  nodes['Position'], elements (Tet4 ... Hex20)    GetNodesIn..., GetInterface (L2)
Abaqus, Ansys, gmsh (S1, S2)    -->  nodeSets, elementSets, surfaceSets (L5)    -->  ComputeEigenmodes (L7, L8)
ImportMeshFromNGsolve           -->  metaData: units, material per element set      ComputeHurtyCraigBamptonModes (L1)
                                     massMatrix, stiffnessMatrix (CSR), ties (S4)    ComputeFreeInterfaceModes (S5)
matrices: imported, or               [_ngsolve: the space fes, for L7]               ComputePostProcessingModes (L3)
ComputeMassAndStiffnessMatrices                                                      CreateFFRFReducedOrderObject (L6)
(the element kernel)                                                                 CreateSolidFEM, the R and N features
```

Rules:
1. A function after the seam has **one name and one argument list for all paths**. NGsolve and PARDISO are a
   `backend` of the same function (L7, L8). The backend changes the linear algebra (the factorization, the element
   integration of the stress modes), not the method: interfaces, weights, constraint rows and the assembly of the
   basis stay in the package code, so all interface types and ties work with every backend.
2. The `...NGsolve` computations (`ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve`,
   `ComputePostProcessingModesNGsolve`) are deprecated wrappers of the backend, removed with `FEMinterface` in 2031.
   `ImportMeshFromNGsolve` is a mesh source and stays, as does `CreateNonlinearFEMObjectGenericODE2NGsolve` (D6).
3. A result does not depend on the path beyond rounding when the mesh is the same and has straight edges
   (`ComputeMassAndStiffnessMatrices` equals NGsolve's matrices to rounding).

### 1.3 What needs the element kernel

Tiers 3 and 4, the nonlinear materials (`MaterialSolidUser`, plasticity), initial stress and the embedded points need
the **element kernel** (`src/Solids/SolidKernel.h`), not a particular mesh source. A mesh from NGsolve, Abaqus or
gmsh with solid elements serves them all. Only imported matrices without elements (an Ansys matrix export alone) are
limited to the linear chain. These features are therefore "internal" in the sense of Exudyn's own element code: the
speed-dependent stiffening of rotors (R) is the first of them.

### 1.4 Conventions of `FEMmodel`

Every function of `FEMmodel` follows these, without aliases. The old names and arguments are only in `FEMinterface`
(L0).

| topic | convention | the old form, in `FEMinterface` only |
|---|---|---|
| capitalization | "Eigenmodes", "PostProcessing"; internal functions private (`_...`) | `ComputeEigenModesWithBoundaryNodes`, `InternalComputePostprocessingMode` |
| geometric names | `GetNodesInBox` | `GetNodesInCube(pMin, pMax)` |
| numbers of modes | `nEigenModes` | `nModes` of `ComputeEigenmodes` |
| materials | `material=` (an item, its dict, or `{elementSetName: material}`) | `youngsModulus, poissonsRatio, density`, `materials` dicts, `KirchhoffMaterial` (deprecated) |
| reference frame | `referencePosition`, `referenceRotationMatrix`, `initialVelocity`, `initialAngularVelocity`, as in the `mbs.Create...` functions; `AddObjectFFRFreducedOrder` keeps its arguments (L6) | `positionRef`, `rotationMatrixRef` |
| interfaces | the interface dicts of `GetInterface`, or node lists (L1) | `boundaryNodesList` and `boundaryNodesWeights` in parallel |
| results | stored and returned | - |
| backend | `backend='native'` (default), `'pardiso'` or `'ngsolve'` (L7, L8) | the `...NGsolve` functions |
| verbose | `verbose` only | `verboseMode`, `timerTreshold` |
| errors | `"FEMmodel.Method: ..."` | - |

### 1.5 Decisions already taken

These are in internals/femPackage.md:
- **D5:** `KirchhoffMaterial` keeps its name; every function takes material items; deprecated since 1.15 (L11).
- **D7:** no added dependency. No `meshio`, `gmsh` or `pypardiso`; the importers are parsers of the package.
- **D8:** no `rotordynamics.py` in `exudyn.FEM`; the gyroscopic matrix stays in CMS.py. The Campbell diagram of a
  `FEMmodel` is computed by `exudyn.analysis.rotordynamics`, which `FEMmodel.ComputeCampbellDiagram` calls
  (internals/analysisPackage.md, decision 8).
- **D10:** a VTU export is an option, not planned.
- **D12:** SciPy is required by `exudyn.FEM`.

---

## 2. Tier 1: the linear CMS chain (built)

### L0. `FEMmodel`, and `FEMinterface` as its deprecated subclass

Built 2026-12-07 (RG15.3.3, #3929). `class FEMmodel(_MeshMixin, ..., _CMSMixin, ...)` in FEMcore.py;
`class FEMinterface(FEMmodel)` in FEM/legacy.py, which only converts: it overrides the functions whose name or
arguments changed, maps them to `FEMmodel` and holds no computation of its own; one `DeprecationWarning` per session at
`FEMinterface()`. The data and the file format are those of `FEMmodel`; `LoadFromFile` reads every old file into both
classes, and the consumers (`mbs.CreateFFRFReducedOrderObject`, `ObjectFFRFreducedOrderInterface`,
`ObjectFFRFinterface`, `nonlinear.CreateSolidFEM`, `CMSObjectComputeNorm`) take both. The library uses no deprecated
name: the 101 models, examples and notebooks moved to `FEMmodel`, the reference values unchanged.
`mbs.CreateFFRFReducedOrderObject(femInterface=...)` and `ObjectFFRFreducedOrderInterface(femInterface)` keep their
argument name. `@Deprecated` decorates classes as well. Tests: `femInterfaceLegacyTest.py` (the old signatures give
the results of `FEMmodel`, the warning once, every use counted); `test_femPublicInterface.py` checks the signatures of
`FEMinterface` against 1.13.6.

### L1. Hurty-Craig-Bampton on interface dicts, sparse, one factorization

Built 2026-12-07 (#3934, #3931; P2 #3938):
`fem.ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, useSparseSolver, computationMode, ..., backend, frame)`,
an interface a node list (equal weights) or a dict of `GetInterface` with its weights and fields.
- **The linear algebra in one place**, `FEM/linearAlgebra.py` (P4): `_Factorize`, `_SaddlePointSolve` and
  `_SmallestEigenvalues` (shift-invert from a fixed start vector, so that results repeat; dense `eigh` for small
  systems). A sparse LU of the whole saddle-point matrix fills in along the dense constraint rows of a large interface
  (139 s for 5041 nodes); `_SaddlePointSolve` factorizes K plus springs on three nodes, which hold the rigid motion,
  and takes the constraint rows and the springs by the Schur complement of their few columns (9.4 s). The constraint
  rows are scaled to the stiffness, else the LU loses digits. RBE3: 441 interface nodes 0.3 s and 0.01 GB against
  6.7 s and 1.0 GB of the dense code, 1681 nodes 2.0 s against out of memory. RBE2: one factorization of $K_{ii}$ for
  the static modes and the eigenmodes.
- **The function split** into `_InterfaceNodesAndWeights`, `_CheckInterfaceRotation`, `_RigidInterfaceMapping`,
  `_InterfaceConstraintRows`, `_FixedBoundaryModes` and `_ConstrainedInterfaceModes`.
- **P2, the type per interface:** a dict may carry its own `'type'`; different types go to `_MixedInterfaceModes`
  (the RBE2/PolynomialIE nodes eliminated, the RBE3/FlexibleIE rows as constraints on the other coordinates, one
  `_SaddlePointSolve`); with one type it reproduces the code of each of the four to 1e-14
  (`test_femMixedInterfaces.py`).
- Later: the frame as the enum `HCBframe` (`firstInterface`, `meanAxis`, `none`; RG15.7.18, #3971), which replaces
  `excludeRigidBodyMotion` (deprecated, #3993); `computationMode=None` computes RBE2 and warns (RG15.7.28, #4059).

### L2. Node selection and weights, vectorized

Built 2026-12-07 (#3932): `GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInBox`, `GetNodesOnLine`,
`GetNodesOnCylinder`, `GetNodesOnCircle` select the candidates by one numpy expression with a margin of rounding and
check each by the expression of the single node, so that the nodes are the same to the bit; on 10^6 nodes a plane
takes 0.02 s against 1.5 s. `GetNodeWeightsFromSurfaceAreas` takes the triangles of the interface by one mask and
adds their areas in the order of before.

### L3. Postprocessing (stress and strain) modes in C++

Built 2026-12-07 (#3939): `exudyn.cFEM.MeshNodalOutputs(positions, elements, displacementFields, material,
outputVariableType, numberOfThreads)` (src/Pymodules/PySolidMeshOutputs.h) evaluates `StrainOrStressAt` of the
element kernel, linear, averaged at the nodes, in threads over the fields; a list of materials with
`elementMaterials`. `ComputePostProcessingModes(material=None, outputVariableType, numberOfThreads, backend)` takes
the materials of `metaData` by default. Against the Python code it replaced 1e-15, against `ObjectSolidFEM`
StressLocal/StrainLocal in the state of each mode 1e-13 (postProcessingModesTest.py).

### L4. One surface extraction

Measured 2026-12-09 (#3994, `tools/benchmarks/femFactorizationTiming.py`): the surface of a Tet10 mesh takes less
than 5 % of the time of its matrices, so no C++. Built 2026-12-09 (RG15.7.23, #3999): one numpy implementation
`_SolidMeshSurface` in mesh.py for `VolumeToSurfaceElements`, `CreateSolidFEM` and the Hex20 warning, 10-20 times
faster, the triangles unchanged to the bit; the faces as `GetSolidSurfaceFaces`, the connected patches as
`GetSolidSurfacePatches(elementSet, featureAngle=pi/5)` (RG15.7.24, #4004); internals/femPackage.md section 3.

### L5. The data of the `FEMmodel`

Built 2026-12-07 (#3930): `AddNodeSet`, `AddElementSet`, `AddSurfaceSet`, `GetNodeSet`, `GetElementSet`,
`GetSurfaceSet`, `CombineSets(name, setNames, operation, kind)`; `surfaceSets` as `[element, face]` rows (the form of
`GetSolidElementFaces`); `SetMaterial(material, elementSet)` and `GetMaterial` with `metaData['materials']`, filled by
the importers and `ComputeMassAndStiffnessMatrices` and read by `CreateSolidFEM` and `ComputePostProcessingModes`;
`metaData['units']`; the check of the one `'Position'` node list where the mesh is set. One file holds a reduced body
with its sets, modes, interfaces, ties and `metaData`. `CMSObjectComputeNorm` takes `ObjectSolidFEM` as well.

### L6. One function for the reduced body

Checked 2026-12-07 (#3933): `mbs.CreateFFRFReducedOrderObject(...)` builds the body with
`ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder` and adds the markers; one code, tested in
femModelSetsTest.py. `AddObjectFFRFreducedOrder` keeps its signature (`positionRef`, `rotationMatrixRef`) and is not
deprecated, nor are `ObjectFFRFreducedOrderInterface` and `ObjectFFRFinterface`, which keep the data for the
user-function path (D6).

### L7. NGsolve as a backend

Built 2026-12-09 (#3988): `backend='native'` (default) or `'ngsolve'` on `ComputeEigenmodes`,
`ComputeHurtyCraigBamptonModes` and `ComputePostProcessingModes`; `'native'` and not `'scipy'`, as the stress modes of
the native backend are C++.
- The eigenmodes and the HCB modes run the code of L1 with the sparse Cholesky factorization of NGsolve
  (`linearAlgebra._NGsolveFactorize`); the eigensolver stays ARPACK over it, not PINVIT, which did not converge
  repeatably. So all interface types and ties work for any mesh, the results are those of `'native'` to 1e-12 (fixed
  nodes) or 1e-8 (free modes), 4 to 5 times faster on 70000 coordinates, slower below about 1000.
- The stress modes set the strains or stresses into the nodal space of the `fes` that `ImportMeshFromNGsolve` keeps in
  `_ngsolve` (a `ValueError` once the nodes are replaced); against the C++ code 5e-16 (Tet4) and 1.5e-14 (Tet10).
- Deviation from P1: the three `...NGsolve` functions are deprecated wrappers in `FEMmodel` (#3993), not in
  `FEMinterface` only, as all NGsolve examples called them on a `FEMmodel`; the examples call the backend.

### L8. PARDISO as a backend

Measured 2026-12-09 (#3994; Tet10 block, 53k / 209k / 466k coordinates; the table in the log, RG15.7.8): the
factorization dominates the HCB modes; SuperLU and EigenSparse end between 50k and 200k coordinates by memory and
time; PARDISO with METIS and the symmetric types is the fastest native solver. Built 2026-12-09 (RG15.7.22, #3998;
internals/sparseSolvers.md section 3): `exudyn.solver.SparseFactorization(A, symmetric, positiveDefinite,
parameters)`, PARDISO only, METIS; selected by `backend='pardiso'` of `ComputeEigenmodes` and
`ComputeHurtyCraigBamptonModes` (RG15.7.24, #4004). Factorization 0.67 / 6.4 / 28.4 s, eigensolve 2.6 / 18.1 / 61.2 s,
1.4 / 5.3 / 11.1 GB. The default SuperLU orders by `permc_spec='MMD_AT_PLUS_A'`: 21.7 instead of 32 s at 53k, 209k
reached (360 s).

### L9. Modal tools and a tested Campbell diagram

Built 2026-12-08 (#3941): `GetRigidBodyDirections(center)`, `ComputeModalMasses(directions)`,
`CheckMassOrthogonality(tolerance)`, `ComputeMAC(modes)` on the mass matrix and `modeBasis`; `CheckStaticResponse(forces,
fixedNodes)`, the full static solution against the one in the span of the modes; modal damping as `dampingRatios` of
`AddObjectFFRFreducedOrder` and `CreateFFRFReducedOrderObject`, by default in the free-free modes
(`dampingModes='freeFree'`, RG15.7.19, #3972), with `ComputeFreeFreeDampingRatios(accuracyTolerance)` (RG15.7.17,
RG15.7.20; #3964, #3983). `ComputeCampbellDiagram` on `exudyn.analysis.rotordynamics`, dense and sparse agreeing to
1e-6, tested against the whirl of the free translations; the eigenvalues of `ComputeEigenmodes` alike for both
solvers (RG15.7.15, #3935).

### L10. Conventions and aliases (merged into L0)

### L11. The deprecation of `KirchhoffMaterial`

Done 2026-12-09 (#3995): every use was the material of the stress modes, which a `MaterialSolidBasic`, `{name:
material}` or the materials stored by `ImportMeshFromNGsolve` cover. `KirchhoffMaterial` is the deprecated subclass
of the private `_KirchhoffMaterial`, which the library uses inside; removed in 2031.

---

## 3. Tier 2: mesh sources, substructures, free interfaces (built)

### S1. The Abaqus parser completed

Built 2026-12-08 in FEM/importAbaqus.py: a keyword parser, every `*Element` block of a part or instance one entry of
`elements`, `*Nset`/`*Elset` with `generate`, `*Surface` of type ELEMENT as surface sets (#3943); `typeName='Assembly'`
with the instances placed by their transformations, `*Include`, the wedges C3D6/C3D15 (#3946); `*Material` with
isotropic `*Elastic` and `*Density` assigned by `*Solid Section` per element set, `*MATRIX OUTPUT` mapped by the node
labels in `metaData['nodeLabels']` (#3951). The export: `ExportToAbaqusInputFile` in FEM/meshExport.py (#3952).

### S2. gmsh, Ansys `.cdb`, Matrix Market

Built 2026-12-08, each a parser of the package (D7): `ImportFromGmsh` (FEM/importGmsh.py, .msh version 4 ASCII; the
solid elements with the mid nodes in the order of Abaqus, the physical groups as element, surface and node sets;
#3953); `ImportFromAnsysArchive` (FEM/importAnsys.py, `.cdb`: `NBLOCK`, `EBLOCK` with the degenerate bricks as wedges,
pyramids and tetrahedra, `CMBLOCK` as sets, the isotropic materials of `MP`/`MPDATA`; #3957); the matrices of Matrix
Market files by `scipy.io.mmread` (#3954). Further formats (Nastran bulk, MED, binary) are left to the user's
conversion, e.g. to Abaqus `.inp`.

### S3. NGsolve-free sister examples

Built 2026-12-09 (#4001): `CMStutorial.py` (sister of `NGsolveCMStutorial.py`) and `CMSexampleCourseNative.py`
(sister of `CMSexampleCourse.py`), the meshes from `QuadMeshBetweenLines`, `CreateExtrudedMesh` and `Merge`; a finer
sister mesh within 0.3 % of the frequencies of a fine NGsolve mesh. The demos `flexBodyDemoSlidingRails.py` and
`flexBodyDemoTiedBodies.py` run without NGsolve as well.

### S4. Merged meshes and ties

Built 2026-12-08: `Merge(otherFem, tolerance=None)` and `MergeCoincidentNodes(tolerance)` (#3944); both delete the
modes. `TieSurfaces(slaveSurfaceSet, masterSurfaceSet, tolerance=1e-6)` (#3945) stores per tie the slave nodes, the
nodes of their master face and the shape functions there in `fem.ties`, saved with the `FEMmodel`. Decided by the
maintainer 2026-12-08: the tie is a set of constraint rows $\mathbf{C}\mathbf{u} = \mathbf{0}$ in the solves
(`_TieConstraintMatrix`), not an elimination $\mathbf{u} = \mathbf{T}\tilde{\mathbf{u}}$ of the matrices, which would
break the convention that the rows of the matrices are the coordinates of all nodes. The eigenmodes take the ties by
`_TiedEigenmodes` (shifted, as a free tied body is singular at 0), the HCB modes by `_MixedInterfaceModes`, each
connected part anchored by `_ComponentAnchors`; the dense solver, `ComputeCampbellDiagram`, the deprecated NGsolve
functions, `Merge` and `MergeCoincidentNodes` raise with ties. Between bodies in the multibody model,
`ObjectJointInterface` and `ObjectConnectorInterfaceSpringDamper` join interfaces (internals/interfaceElements.md).

### S5. Free-interface bases and the mean-axis frame

Built 2026-12-09 (RG15.7.14, #3987): `ComputeInertiaReliefModes(loadVectors, appendToBasis=True)`,
`ComputeFreeInterfaceModes(interfaces, nEigenModes, computationMode=RBE3, useSparseSolver=True, interfaceFields=())`
and `CheckMeanAxisConditions(modes=None)`, documented in FEMmodes.md, *Reference conditions*; the frame
`HCBframe.meanAxis` of the HCB modes (#3971). Deviations from the sketch: no `support` (the inertia relief is one
saddle-point solve with the six rows $\boldsymbol{\Phi}_r^\mathrm{T}\mathbf{M}$), `useSparseSolver` instead of
`backend`, only RBE3 and FlexibleIE interfaces (a rigid interface is not free).

The method, as built: the basis contains no rigid-body motion, so `ObjectFFRFreducedOrder` needs no change.
Inertia relief, Herting and Rubin are a mode computation only; Herting and Rubin span the same space here (their
residual attachment modes differ by a part in the span of the free-interface modes) and Exudyn projects the full
matrices and connects by markers, so one computation gives both. Every such mode is mass-orthogonal to the rigid-body
modes $\boldsymbol{\Phi}_r$, which is the linearized Tisserand (Buckens) condition
$\boldsymbol{\Phi}_r^\mathrm{T}\mathbf{M}\boldsymbol{\Psi} = \mathbf{0}$: the mean-axis frame is a property of the
basis, independent of the origin of the frame. With such a frame, joints act on the interface markers, not on the
reference node. The global boundary coordinate formulation (GBCF) is not considered: its coordinates are the global
poses of the interfaces, a new superelement beside `ObjectFFRFreducedOrder`.

### S6. Mesh tools

| tool | content | state |
|---|---|---|
| mesh checks | `CheckMesh`: inverted and degenerate elements, unused and duplicate nodes, connected components | built (#3996) |
| units | `ScaleGeometry(factor)` | built (#3997) |
| structured meshes | `CreateCylinderMesh`, `CreateRotorMesh` (#4000); `CreateBlockMesh` placed by an HT, `Transform`, the 2D quad meshes, `CreateExtrudedMesh` straight or along a screw, the hexahedra split (RG15.7.16, #3947-#3950); linear to quadratic meshes (#4007) | built |
| load distribution | nodal loads from a pressure or a traction on a surface set | built (#4006) |
| | the revolution of a triangulation, refinement, modal loads | open |
| fixed-base reduced bodies | CMS without a floating frame, for foundations and housings: `CreateLinearFEMObjectGenericODE2` with a mode basis, or `ObjectFFRFreducedOrder` on a fixed node | open |
| thermal | thermal load cases of reduced bodies; temperature fields from the heat equation of RG15.2 | open |

### Left of tiers 1 and 2

- `frameOrigin='centerOfMass'` of `CreateFFRFReducedOrderObject`, which shifts the reference position of a mean-axis
  basis (S5).
- The momentum check of the elastic part in a simulation with the mean-axis frame (S5).
- The open tools of S6.

### S7. `ObjectSolidFEM` of several element types (built 2026-12-12, RG15.11)

One `ObjectSolidFEM` holds a mesh of all seven types, so that the superelement markers, the interfaces of a reduced
body and the outputs see the whole mesh. As built (RG15.11.1 to RG15.11.5, #4068, #4075, #4080, #4086, #4062):
- `elementNodes` has the columns of the largest element, the rows of the smaller elements padded with -1; the type of
  an element is the number of its entries before the padding (no parameter `elementTypes`); the elements in the order
  given. The padding was kept against blocks per type or a flat list (RG15.11.9): its memory is small against the data
  of an element.
- Per element its nodes, its points and the starts of its data (`ElementLayout`); a mesh of one type keeps the strides
  of one element (`uniformLayout`), so its results stay the same to the bit and its speed within a few percent; the
  parallel tasks split the elements by their cost, points x nodes^2.
- A nonzero `numberOfIntegrationPoints` must be a rule of every type of the mesh; `initialStress`, the history and the
  outputs at the points by the point offsets of each element; `convectionFaces` with the faces of the type of the
  element; the materials per element independent of the type.
- `FEMmodel.GetSolidElements(padded=True)` gives the padded matrix; `CreateSolidFEM` creates one object of any mix,
  `CreateSolidElementsFromFEM` single elements of any type on its nodes; `ComputeMassAndStiffnessMatrices`,
  `ComputePostProcessingModes` and `MeshNodalOutputs` take any mix. `ObjectSolidElement` objects built by hand stay as
  they are.
- A material with a history is for the tetrahedra only; `FEMmodel.ConvertToTetrahedra` splits a mesh of other types into tetrahedra first (#4168).

The user documentation is FEMsolids.md, section *A mesh of several element types*; the inside
[internals/solidElements.md](../internals/solidElements.md) section 10.

---

## 4. Background: the reduced FFRF body and where the nonlinearity enters

Built, and described in [internals/reducedNonlinear.md](../internals/reducedNonlinear.md) section 2: with a constant
basis, enriched by nonlinear shapes, the mass matrix, the quadratic velocity vector and the markers of
`ObjectFFRFreducedOrder` stay exact, and only the elastic force
$\mathbf{f}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q})$ becomes
nonlinear, for St. Venant-Kirchhoff the exact cubic polynomial of `ComputeReducedSVKTensors`. The frame of a nonlinear
body is that of its basis (P7): the first interface for a part between joints, the mean-axis frame of S5 for free
rotors and disks; the snapshots take the support of that frame.

---

## 5. Tier 3: rotordynamics, stress stiffening

Built (RG16.15, RG16.16, closed 2026-12-13): the stiffening of the centrifugal prestress of reduced bodies, the
geometric stiffening matrices and the parametric stiffening fitted over the speed, in `exudyn.FEM` and
`ObjectFFRFreducedOrder`, with the reduced Campbell diagram and the full-mesh references. How it works inside, with
its decisions and tests, is [internals/reducedStiffening.md](../internals/reducedStiffening.md); the user side is the
section *The stiffening of rotating bodies* of the manual page [FEMmodes.md](../../manual/FEMmodes.md); the
measurements of each work package are in the log of revision 1.15 (anchors `rg16-15-...`, `rg16-16-...`). The work
packages keep their names, which sections 6 to 8 cite:

- **R0. Mesh evaluator** - `exudyn.FEM.nonlinear.MeshEvaluator`, in C++ for all element types
  ([internals/solidElements.md](../internals/solidElements.md)).
- **R1. The tangent at a prestressed state** - `ComputeMassAndStiffnessMatrices(prestressState=...)`.
- **R2. Euler and Coriolis loads of a moving frame in `ObjectSolidFEM`** - `LoadDistributed` of type `FrameMotion`.
- **R3. Geometric stiffening matrices** - `GetInertiaLoadVectors`, `ComputeGeometricStiffeningMatrices`.
- **R4. The stiffening in the reduced body** - `geometricStiffnessMatrices` of `ObjectFFRFreducedOrder`.
- **R5. Reduced Campbell diagram** - `ComputeCampbellDiagram(reduced=True, geometricStiffening=True)`.
- **R6. Prestressed and parametric reduced models** - `ComputeParametricStiffeningMatrices`, the
  `parametricStiffness...` parameters of `ObjectFFRFreducedOrder`.

**What is open:**

- **The accelerations in the stiffening (P9).** `GetInertiaLoadVectors` and `ComputeGeometricStiffeningMatrices`
  give the matrices of the angular acceleration $\dot{\boldsymbol{\omega}}$ and the acceleration $\mathbf{a}$ of the
  frame (gravity included), but the object takes only the six $\omega_i\omega_j$. The accelerations couple into the
  mass matrix: either implicit, with a Jacobian with respect to the accelerations, or lagged from the previous step.
  The layout is reserved: the same parameter with $12m$ rows (P15). Built only when a test needs it, e.g. a blade on a
  hub with a large angular acceleration or a body under a large translational acceleration.
- **Variants of the tests of R4** (`ffrfGeometricStiffeningTest.py`, `ffrfSpinUpSolidTest.py`):
  - test 1, the spin-up beam, against ANCF: left out, `ObjectBeamGeometricallyExact2D` and the full
    `ObjectSolidFEM` are the references;
  - test 2, the rotating blade: the reduced body is checked against the frequencies of Hodges and Rutkowski, and the
    full mesh with `FrameMotion` against the same values (`solidFEMFrameMotionTest.py`), not the two against each
    other;
  - test 5, the basis independence: built as the time response of the rotor struck sideways (frame `'none'` against
    the mean-axis frame, 2.6 percent with the stiffening, 15 percent without), not as the comparison of the two
    Campbell diagrams.
- **A new stiffness matrix** (`fem.stiffnessMatrix` set or recomputed) does not clear `modeBasis` nor the stiffening
  computed with the former matrix; only a new `modeBasis` clears them.
- **Orthotropic bearings** with the frame spinning with the rotor give equations periodic in time;
  `ffrfRotorCampbellTest.py` checks them at standstill only. A rotor object in a non-rotating frame is not planned
  (P17).

---

## 6. Tier 4: geometric nonlinearity of reduced bodies

Built (RG16.17): the basis enriched by modal derivatives and nonlinear snapshots, the whole elastic force by ECSW on a
few sampled elements, its item `ObjectReducedSolidForces`, the SVK tensors as the reference and the interface markers in
BestFit. How it works inside, with its measurements, decisions and tests, is
[internals/reducedNonlinear.md](../internals/reducedNonlinear.md); the user side is the sections *The enriched basis of
a geometrically nonlinear body* and *The hyper-reduced elastic force* of the manual page
[FEMmodes.md](../../manual/FEMmodes.md); the measurements of each work package are in the log of revision 1.15
(anchors `rg16-17-...`). The work packages keep their names, which sections 7 and 8 cite:

- **N1. Enriched basis** - `ComputeModalDerivatives`, `ComputeNonlinearSnapshots`, `EnrichBasis`.
- **N2. ECSW training** - `MeshEvaluator.ProjectedElementForces(Psi, Q, elementNumbers)`, `TrainECSW` of the whole
  force with the linear stiffness rows, streamed in blocks.
- **N3. The item of the hyper-reduced force** - `ObjectReducedSolidForces`,
  `CreateFFRFReducedOrderObject(..., hyperReduction=True)`.
- **N4. The range of BestFit** - measured on the link of `ffrfHyperReducedLinkTest.py` up to 3.5 rad.
- **N5. Exact SVK tensors** - `ComputeReducedSVKTensors`, the Python reference (P21).
- **N6. Quadratic manifold** - not planned (P23): it makes every inertia term configuration dependent; reconsidered
  only if a test needs fewer coordinates than N1 gives.

**What is open:**

- **A cheaper tangent of the item.** Its Jacobian costs 16 to 32 µs per sampled element ($m$ = 38 to 71), almost all
  of it the projection $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$, and 8 to 30 percent of a
  dynamic run with the modified Newton (measured, [reducedNonlinear.md](../internals/reducedNonlinear.md) section 5).
  What is left: the upper triangle only (the tangent is symmetric; a third of the products of the projection, results at
  round-off), a blocked product (summation order per platform). Neither the projection from the integration points
  (the same $nm^2$) nor a parallel loop (nested in the loop of the system over the objects) pays.
- **The snapshots of averaging interfaces.** `ComputeNonlinearSnapshots` moves every interface as a rigid surface
  (RBE2); an RBE3 or FlexibleIE interface would be moved by a joint on `MarkerSuperElementRigid` in BestFit with a
  prescribed offset, which is not built.
- **Dynamic snapshots.** The training takes any states (`snapshotCoordinates`); the states of a full `ObjectSolidFEM`
  run or of a short reduced Galerkin run (lean training, Rutzmoser-Rixen: on the cantilever 99 elements and 5.6e-4
  against 97 and 6.6e-4 from the static states) have no function of their own.
- **The file of `ObjectFFRFreducedOrderInterface`** saves the stiffening, not the parameters of the item: a loaded
  interface refuses `hyperReduction=True`; the `FEMmodel` file has `fem.hyperReduction`.
- **A fixed base**: the item on `ObjectFFRFreducedOrder` with `computeFFRFterms=False` is possible, but neither created by
  `CreateFFRFReducedOrderObject` nor tested.
- **Stresses**: the `outputVariableModeBasis` stresses stay linear in $\mathbf{q}$; the nonlinear stress of a state is
  `MeshEvaluator.IntegrationPointStresses(Psi q)` in postprocessing, not an output of the item.
- **Damping**: the item has no damping; the damping of the body is computed from the linear reduced stiffness.

---

## 7. Work packages

Effort: S is under a day of agent work, M a few days, L a week or more. Each includes its test model and
documentation. The work packages L0-L11 and S1-S5 are built (sections 2 and 3, RG15.3.3 and RG15.7), S6 in part
and S7 by RG15.11; the rest of tiers 1 and 2 is listed at the end of section 3.

| WP | content | depends on | effort |
|---|---|---|---|
| S6 | the open mesh tools of section 3 | L5 | S each |
| R0 | mesh evaluator in C++ for all types | - | M |
| R1 | `prestressState` | R0 | S |
| R2 | Euler and Coriolis frame loads in `ObjectSolidFEM` | - | S-M |
| R3 | `GetInertiaLoadVectors`, `ComputeGeometricStiffeningMatrices` | R0, S5 | M |
| R4 | stiffening in `ObjectFFRFreducedOrder` (prototype, then C++) | R3 | M-L |
| R5 | reduced Campbell diagram | R3, L9, RG16.16.2 | S |
| R6 | parametric prestressed model | R1, R2, R3 | M |
| N1 | modal derivatives, snapshots, `EnrichBasis` | R0, L8 | M |
| N2 | `ProjectedElementForces` of a subset, `TrainECSW` (streamed, the linear rows), Python prototype | R0, N1 | M |
| N3 | `ObjectReducedSolidForces`, `hyperReduction` of `CreateFFRFReducedOrderObject` | N2 | L |
| N4 | the range of BestFit | N3 | S |
| N5 | SVK tensors in Python, the reference | R0 | S |
| N6 | quadratic manifold | not planned | - |

**Sequence** (tiers 1 and 2 built in this order: L0, L5, L2, L6, L1, L3, L9, L7, L4, L8, L11; S5, S1/S2, S3, S4, S6):
1. R3, R4 (prototype, then C++) - the first visible result: the rotor of RG16.16.1 and the spin-up beam - then R5,
   R2, R1 and R6; R0 in C++ with tier 4. Tier 3 is done (RG16.15 and RG16.16 closed 2026-12-13).
2. N1, N2 with N5 as its reference and the Python prototype, N3, then N4. Tier 4 is done (RG16.17).

**The sub-steps of tiers 1 and 2** were RG15.3.3 (L0) and RG15.7.1 to RG15.7.29, in the order decided 2026-12-07,
small foundations first, each one commit with its test and documentation, all written for `FEMmodel` only; the
plan of revision 1.15 lists them with their issues, the log their results.

**The sub-steps of tiers 3 and 4** (the plan steps RG16.15-RG16.17, added 2026-12-10, in the sequence above; tier 4
revised first by RG16.17.1):

| step | sub-step | WP | needs |
|---|---|---|---|
| RG16.15.1 | the tangent and $\mathbf{K}_G$ from the temporary system, all element types (built 2026-12-10, #4029, tested #4031) | R0 (prototype) | P16 |
| RG16.15.2 | `prestressState` (built 2026-12-10, #4036) | R1 | RG16.15.1 |
| RG16.15.3 | `MeshEvaluator` in C++ (built 2026-12-11, #4052) | R0 | RG16.17.1 |
| RG16.15.4 | the tangents of tier 3 by `MeshEvaluator` (built 2026-12-11, #4055) | R0, R1, R3 | RG16.15.3 |
| RG16.15.5 | `meanDilatation`, an element in several element sets (built 2026-12-11, #4056) | R1 | RG16.15.4 |
| RG16.16.5 | `GetInertiaLoadVectors`, `ComputeGeometricStiffeningMatrices` (built 2026-12-10, #4029) | R3 | RG16.15.1, S5 |
| RG16.16.6 | the stiffening through `forceUserFunction`, R4 tests 1-3 (built 2026-12-10, #4032) | R4 (prototype) | RG16.16.5 |
| RG16.16.7 | `geometricStiffnessMatrices` of `ObjectFFRFreducedOrder` (built 2026-12-10, #4034) | R4 | RG16.16.6 |
| RG16.16.8 | the reduced Campbell diagram with stiffening (built 2026-12-11, #4044) | R5 | RG16.16.2, RG16.16.5 |
| RG16.16.9 | Euler and Coriolis frame loads in `ObjectSolidFEM` (built 2026-12-10 as `LoadDistributed` FrameMotion, #4033) | R2 | - |
| RG16.16.10 | prestressed and parametric reduced models (built 2026-12-11, #4053) | R6 | RG16.15.2, RG16.16.5, RG16.16.9 |
| RG16.16.19 | the speed polynomial of any degree, the static offsets, the parameters of `ObjectFFRFreducedOrder` (built 2026-12-11, #4054) | R6 | RG16.16.10 |
| RG16.16.11-24 | the findings of the steps above: Tait-Bryan frames, the Campbell diagram, the save and load, the rotor examples of Holzinger et al., the full mesh in the turning frame, the signs of the modes (2026-12-11 to 2026-12-13) | R4, R5, R6 | - |
| RG16.17.1 | tier 4 revised on measurements (2026-12-12, #4020) | - | RG16.15.3 |
| RG16.17.2 | modal derivatives, snapshots, `EnrichBasis` (built 2026-12-12, #4087) | N1 | RG16.15.3 |
| RG16.17.3 | ECSW training of the whole force, streamed, the SVK tensors as its reference, and a Python prototype (built 2026-12-12, #4089) | N2, N5 | RG16.17.2 |
| RG16.17.4 | `ObjectReducedSolidForces` (built 2026-12-12, #4104), the link between two joints (2026-12-13, #4105) | N3 | RG16.17.3 |
| RG16.17.5 | the range of BestFit; the tensors against ECSW (measured 2026-12-13, #4148) | N4, N5 | RG16.17.4 |
| RG16.17.4.2-3, RG16.17.6 | the findings: the strain of the kernel from the displacement gradient (#4151), the warning of snapshots that move the clamped interface (#4107), the ties of the NNLS (#4161) | N1-N3 | - |

---

## 8. Decisions

**Taken by the maintainer (2026-12-05):**
- the linear CMS chain first;
- the matrices as the seam between the paths, with NGsolve as a backend;
- the analysis of nonlinear dynamics in its own note;
- tiers by dependency and value.

**Taken by the maintainer (2026-12-07):**
- `FEMinterface` deprecated as a whole: the new class `FEMmodel`, `FEMinterface` its subclass with the old signatures
  (L0);
- deprecations last four years; `FEMinterface` is removed in 2031;
- P1, P2 and P3 as recommended, P4 with one place for the sparse linear algebra now (below);
- the order of the sub-steps 0-11 of section 7;
- methods for larger systems require scipy right away; the dense path is the one of the tests, as its results repeat
  (internals/analysisPackage.md section 2);
- P5, P6, P7, P8, P9 and P11 as recommended; P10 with SVK and the hyperelastic laws, no history materials planned now.

**The questions, with the decision or the recommendation:**

| # | question | recommendation |
|---|---|---|
| P1 | NGsolve: `backend='ngsolve'` on the common functions of `FEMmodel`, or separate `...NGsolve` functions with aligned arguments in `FEMmodel` | **decided 2026-12-07**: backend (L7); the old functions as wrappers, removed with `FEMinterface` - built as deprecated wrappers in `FEMmodel` (L7) |
| P2 | interface type per interface (`'type'` in the interface dict) to mix RBE2, RBE3 and FlexibleIE in one basis | **decided 2026-12-07**: yes, after L1; `computationMode` stays the default |
| P3 | the old HCB arguments (`boundaryNodesList`, `boundaryNodesWeights`, `verboseMode`, `timerTreshold`) | **decided 2026-12-07** by L0: only in `FEMinterface` |
| P4 | name and place of the factorization class (L8) | **decided 2026-12-07**: one place inside `exudyn.FEM` for the sparse factorization and the eigenvalue problems from L1 on (`FEM/linearAlgebra.py`, private functions: the factorization of a matrix or a saddle-point system, its solves with many right-hand sides, shift-invert `eigsh` with a fixed start vector, a dense path for small systems). L1, L7, L9 and S5 call it; `exudyn.solver.SparseFactorization` of L8 plugs in there as `backend='pardiso'`. |
| P5 | free-interface reduction: a function `ComputeFreeInterfaceModes` or a computation mode of the HCB function; inertia relief first | **decided 2026-12-07**: a function of its own, beside the HCB function; `ComputeInertiaReliefModes` first (smallest, most uses: gravity, centrifugal shapes for R3) |
| P6 | geometric stiffening: parameters of `ObjectFFRFreducedOrder` or a separate item | **decided 2026-12-07**: parameters of `ObjectFFRFreducedOrder` - it needs the angular velocity of the rigid body node, which the object has |
| P7 | the frame of nonlinear models | **decided 2026-12-07**: the interface-attached frame as default; the mean-axis frame of S5 for free rotors and disks |
| P8 | the linear part of the nonlinear force | **decided 2026-12-07**: exact in `stiffnessMatrixReduced`, only the remainder hyper-reduced; failed on the measurements of RG16.17.1 (internals/reducedNonlinear.md section 6), replaced by P19 |
| P9 | accelerations in the stiffening (R4) | **decided 2026-12-07**: only $\omega_i\omega_j$ in the first version; the accelerations lagged later if a test needs them |
| P10 | materials of the hyper-reduced force | **decided 2026-12-07**: SVK and the hyperelastic laws; history materials not planned |
| P11 | names | **decided 2026-12-07**: `ObjectReducedSolidForces` for N3; `MeshEvaluator`, `ComputeGeometricStiffeningMatrices`, `TrainECSW` as above |

**The questions of tiers 3 and 4 (2026-12-10, after RG16.16.1)**; P12-P18 decided by the maintainer as recommended:

| # | question | recommendation |
|---|---|---|
| P12 | where the stiffening data live, and how they stay consistent with the basis | **decided 2026-12-10**: `fem.geometricStiffening` = {'loadCases', 'matrices' ($k\times m\times m$), 'support', 'basisColumns'}, saved and loaded by `SaveToFile` as an optional key; every function that computes a new basis clears it; `CreateFFRFReducedOrderObject` refuses matrices whose size differs from the basis. The ECSW data of N2 later the same way (`fem.hyperReduction`) |
| P13 | who adds the centrifugal static shapes to the basis | **decided 2026-12-10**: the basis functions, before R3 (`ComputeInertiaReliefModes(fem.GetInertiaLoadVectors(['omegaSquared']))`); R3 never changes the basis and reports the part of $\mathbf{u}_k$ outside its span; `appendStaticShapes` dropped |
| P14 | the support of the unit load cases | **decided 2026-12-10**: `support=None` follows the frame of the basis: the first interface clamped for `firstInterface` (blades, arms), inertia relief for `none` and `meanAxis` (rotors, free bodies); explicit `'inertiaRelief'` or an interface index |
| P15 | the layout of the stiffening in `ObjectFFRFreducedOrder` | **decided 2026-12-10**: one numpy matrix `geometricStiffnessMatrices` of $6m\times m$ in the fixed order of the $\omega_i\omega_j$, no list of load case names (no new parameter type); the accelerations extend it to $12m$ rows; R6 a parameter of its own later |
| P16 | the element kernel of tier 3: the C++ `MeshEvaluator` first (tetrahedra), or the temporary system | **decided 2026-12-10**: the temporary system of `ComputeMassAndStiffnessMatrices` for R1 and R3: all element types now (the rotors are Hex20), the stiffening is computed once per model; the C++ evaluator with tier 4, for the types of `ObjectSolidFEM` and `ObjectSolidElement`. Since RG16.15.4 (#4055) the C++ evaluator serves R1 and R3 as well |
| P17 | a rotor in a non-rotating frame (the axisymmetric rotor, $\mathbf{M}\ddot{\mathbf{q}} + (\mathbf{D}+\Omega\mathbf{G})\dot{\mathbf{q}} + \mathbf{K}\mathbf{q}$, constant coefficients with orthotropic bearings): a new object, an option, or not | **decided 2026-12-10**: not now: the frame spinning with the rotor is general (unsymmetric rotors, blades, cracks) and simulates orthotropic bearings correctly; the constant-coefficient Campbell diagram comes from the matrices (`FEMmodel.ComputeCampbellDiagram`, fixed frame, RG16.16.4; R5 with an axisymmetric basis); a new object only if users need it in time simulations |
| P18 | R4 together with the hyper-reduced force of N3 on one body | **decided 2026-12-10**: exclusive: the nonlinear force contains the stiffening when the basis has the centrifugal shapes; the creating functions refuse the pair |

**The questions of tier 4 (2026-12-12, RG16.17.1)**, decided by the maintainer 2026-12-12 as recommended:

| # | question | recommendation |
|---|---|---|
| P19 | the linear part of the hyper-reduced force (revises P8) | **decided 2026-12-12**: the whole elastic force by ECSW, the $m^2$ entries of the linear reduced stiffness in the training; `stiffnessMatrixReduced` zero on a body with the item. The remainder on top of the exact $\mathbf{K}_r$ gave errors of 0.2 to 3 and an indefinite tangent |
| P20 | the training of a large mesh (the 2.4 GB of $\mathbf{G}$) | **decided 2026-12-12**: `ProjectedElementForces(..., elementNumbers)` and `TrainECSW` streamed in blocks under a memory limit, the elements in random order, the target of the whole mesh; no column-wise or matrix-free $\mathbf{G}$ |
| P21 | the SVK tensors | **decided 2026-12-13**, on the timings of RG16.17.5 (faster than the item only to $m \approx 20$, twenty times slower and 154 MB at $m = 67$): the tensors stay a Python function (`ComputeReducedSVKTensors`), the exact reference of SVK and a second way for comparisons; no evaluation of the item by tensors |
| P22 | the rotation mode of the interface markers of a nonlinear reduced body | **decided 2026-12-12**: BestFit by default with `hyperReduction=True`; Alternative stays the default otherwise |
| P23 | the quadratic manifold (N6) | **decided 2026-12-12**: not planned; reconsidered only if a test needs fewer coordinates than N1 gives |

---

## 9. References

Marked * : bibliographic data seen only in search results (not on a fetched page) - check before citing.

**Rotordynamics and the FFRF**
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
- Chaturantabut S., Sorensen D.C.: Nonlinear model reduction via discrete empirical interpolation. SIAM J. Sci. Comput. 32 (2010) 2737-2764. doi:10.1137/090766498 *
- Weeger O., Wever U., Simeon B.: On the use of modal derivatives for nonlinear model order reduction. IJNME 108 (2016) 1579-1602. doi:10.1002/nme.5267 *
- Rutzmoser J.B., Rixen D.J.: A lean and efficient snapshot generation technique for the hyper-reduction of nonlinear structural dynamics. CMAME 325 (2017) 330-349. doi:10.1016/j.cma.2017.07.009 *
- Lawson C.L., Hanson R.J.: Solving Least Squares Problems. Prentice-Hall (1974); SIAM reprint (1995). *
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
