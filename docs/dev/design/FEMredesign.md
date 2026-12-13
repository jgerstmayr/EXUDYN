# FEM: the open design of exudyn.FEM, reduced and solid bodies

A design note of the open work on `exudyn.FEM`, on reduced bodies (`ObjectFFRFreducedOrder`) and on the solid
elements (`ObjectSolidFEM`): the linear component mode synthesis chain, mesh sources, free-interface bases,
rotordynamics with stress stiffening, and geometrically nonlinear reduced bodies. It gives each feature its method,
what it builds on, its function interface, and a triage. What is built is described in the internals pages:
- [internals/femPackage.md](../internals/femPackage.md): the package, the mixins of `FEMinterface`, decisions D1-D12;
- [internals/superElements.md](../internals/superElements.md): the markers of reduced and solid bodies, BestFit;
- [internals/interfaceElements.md](../internals/interfaceElements.md): FlexibleIE, PolynomialIE, `GetInterface`, the
  interface joint and spring-damper;
- [internals/solidTetrahedra.md](../internals/solidTetrahedra.md): the element kernel;
- [internals/surfaces.md](../internals/surfaces.md): the surface markers;
- [internals/materials.md](../internals/materials.md): the material items.

The analysis of nonlinear dynamics (bifurcation diagrams, Lyapunov exponents, continuation) is a separate note,
[nonlinearDynamicsTools.md](nonlinearDynamicsTools.md). The modal tools on matrices (MAC, effective masses, modal
damping, mode tracking) and the rotordynamics of any model are in `exudyn.analysis`
([internals/analysisPackage.md](../internals/analysisPackage.md)). Checked against the code on 2026-12-07; the sub-steps are those of
RG15.7, in the order of section 7.

The new functions live in the class `FEMmodel`, which takes the place of `FEMinterface`. `FEMinterface` becomes its
deprecated subclass, with the old names and arguments (L0, maintainer 2026-12-07). The data and the files stay the
same. In this note `fem` is a `FEMmodel`, and `FEMinterface` names the class of today.

---

## 0. Summary and triage

**Decisions of the maintainer (2026-12-05):**
- The linear CMS chain comes first: the functions users run today should be fast, robust and alike.
- The matrices are the seam between the paths (section 1.2).
- The analysis of nonlinear dynamics stays in its own note.
- The tiers are ordered by dependency and value, not tied to a release.

**Decisions of the maintainer (2026-12-07):**
- `FEMinterface` is deprecated as a whole, not function by function. The new class is `FEMmodel`, and `FEMinterface`
  becomes its subclass with the old signatures (L0).
- Deprecations last four years: `FEMinterface` is deprecated since 1.15 and removed in 2031 (CODING_STYLE.md §10.5,
  DECISIONS.md D20).

| tier | features | builds on | paths | effort |
|---|---|---|---|---|
| **1. Linear CMS chain** | L0 the class `FEMmodel`, `FEMinterface` its deprecated subclass; L1 HCB on interface dicts, sparse and with one factorization; L2 vectorized node selection and weights; L3 stress modes in C++; L4 surface and weights in C++; L5 the data of the `FEMmodel`; L6 one function for the reduced body; L7 NGsolve as a backend; L8 a factorization of Exudyn's sparse solvers (after a timing); L9 modal tools and a tested Campbell diagram; L10 (merged into L0); L11 the deprecation of `KirchhoffMaterial` | the existing CMS.py, mesh.py, the element kernel | all | S-M each; about 4-6 weeks of agent work in total |
| **2. Sources, substructures, free interfaces** | S1 the Abaqus parser completed; S2 gmsh, Ansys `.cdb`, Matrix Market; S3 NGsolve-free sister examples; S4 merged meshes and ties; S5 free-interface bases and the mean-axis frame; S6 mesh tools | L1, L4, L5 | all | S-M each |
| **3. Rotordynamics** | R0 mesh evaluator; R1 tangent at a prestressed state; R2 Euler and Coriolis loads of a moving frame; R3 geometric stiffening matrices; R4 the stiffening in the reduced body; R5 reduced Campbell diagram; R6 parametric prestressed models | L1, L8, S5, the element kernel (R0, `MeshEvaluator`) | SolidFEM kernel only | M each, R4 L |
| **4. Nonlinear reduced bodies** | N1 enriched basis (modal derivatives, snapshots); N2 ECSW training of the whole force, streamed; N3 the item of the hyper-reduced force, the interface markers; N4 the range of BestFit; N5 exact SVK tensors; N6 quadratic manifold (not planned) | R0, L8 | SolidFEM kernel only | M-L |

`noStaticModes` of `ComputeHurtyCraigBamptonModes` gives the fixed-boundary eigen modes, and `fem.interfaces` is
saved and loaded with the `FEMinterface` (both fixed after checking this note, #3913, #3914).

---

## 1. The three paths and the seam

### 1.1 Today

| path | mesh | matrices | modes | stress modes | body |
|---|---|---|---|---|---|
| **FEMinterface** (own or imported) | `CreateBlockMesh`, `ImportFromAbaqusInputFile`, `ReadNodalCoordinatesFromAnsys`, `ReadElementsFromAnsys` | imported (`ReadMassMatrixFromAbaqus`, ..., `...FromAnsys`) or `ComputeMassAndStiffnessMatrices(material)` from the element kernel | `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes` (dense), `ComputeHurtyCraigBamptonModes` (RBE2, RBE3, FlexibleIE, PolynomialIE) | `ComputePostProcessingModes` (Tet4 in a Python loop with a pool, Tet10 vectorized) | `mbs.CreateFFRFReducedOrderObject`, `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder`, `CreateLinearFEMObjectGenericODE2` |
| **NGsolve** | `ImportMeshFromNGsolve` (boundary node sets from the boundary names) | from NGsolve's bilinear forms | `ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve` (RBE2 only) | `ComputePostProcessingModesNGsolve` | the same; `CreateNonlinearFEMObjectGenericODE2NGsolve` (nonlinear, user function) |
| **SolidFEM** | any `FEMinterface` with TET4/TET10 | the kernel, as above | the same | none of its own | `nonlinear.CreateSolidFEM`, `CreateSolidElementsFromFEM`, `InitialStressFromFunction` |

The parallel functions differ in their arguments:
- `verbose` against `verboseMode` and `timerTreshold`.
- The NGsolve variants take the NGsolve objects (`bfM`, `bfK`, `fes`).
- The NGsolve HCB has no weights, no computation mode, no `excludeRigidBodyMotion`.
- The material is `material=` in the newer functions, `density, youngsModulus, poissonsRatio` or `materials` in the
  older ones.
- The reduced body takes `positionRef`, `rotationMatrixRef` in `AddObjectFFRFreducedOrder`, but `referencePosition`,
  `referenceRotationMatrix` in `CreateFFRFReducedOrderObject`.

### 1.2 The seam: the `FEMmodel` with its matrices

Every path ends in the same data, and every function after it takes only the `FEMmodel`:

```
mesh source                          the seam (FEMmodel)                             path-independent functions
-------------------------            -----------------------------------------       ----------------------------------
CreateBlockMesh, S6  -->  nodes['Position'], elements (TET4/TET10, ...)   GetNodesIn..., GetInterface (L2)
Abaqus, Ansys, gmsh (S1, S2)    -->  nodeSets, elementSets, surfaceSets (L5)    -->  ComputeEigenmodes (L7)
ImportMeshFromNGsolve           -->  metaData: units, material per element set      ComputeHurtyCraigBamptonModes (L1)
                                     massMatrix, stiffnessMatrix (CSR)               ComputeFreeInterfaceModes (S5)
matrices: imported, or               [_ngsolve: the forms, for the backend L7]       ComputePostProcessingModes (L3)
ComputeMassAndStiffnessMatrices                                                      CreateFFRFReducedOrderObject (L6)
(the element kernel)                                                                 CreateSolidFEM, the R and N features
```

Rules:
1. A function after the seam has **one name and one argument list for all paths**. Where NGsolve is faster, it is a
   `backend='ngsolve'` of the same function (L7). The backend changes the linear algebra (the factorization, the
   eigensolver, the element integration of the stress modes), not the method: interfaces, weights, constraint rows and
   the assembly of the basis stay in the package code. So the NGsolve backend of the HCB modes gets RBE3,
   FlexibleIE and PolynomialIE as well.
2. The `...NGsolve` computations (`ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve`,
   `ComputePostProcessingModesNGsolve`) are thin wrappers in `FEMinterface` only. `FEMmodel` has `backend='ngsolve'`
   instead. `ImportMeshFromNGsolve` is a mesh source and stays in `FEMmodel`, as do
   `CreateNonlinearFEMObjectGenericODE2NGsolve` (D6) and `KirchhoffMaterial` until L11.
3. A result does not depend on the path beyond rounding when the mesh is the same and has straight edges. Tests run
   both paths on one mesh where NGsolve is installed (`ComputeMassAndStiffnessMatrices` equals NGsolve's matrices to
   rounding today).

### 1.3 What needs the element kernel

Tiers 3 and 4, the nonlinear materials (`MaterialSolidUser`, plasticity), initial stress and the embedded points need
the **element kernel** (`src/Solids/SolidKernel.h`), not a particular mesh source. A mesh from NGsolve, Abaqus or
gmsh with TET4/TET10 elements serves them all. Only imported matrices without elements (an Ansys matrix export
alone) are limited to the linear chain. These features are therefore "internal" in the sense of Exudyn's own element
code: the speed-dependent stiffening of rotors (R) is the first of them.

### 1.4 Conventions of `FEMmodel`

Every function of `FEMmodel` follows these from L0 on, without aliases. The old names and arguments are only in
`FEMinterface` (L0).

| topic | today | convention |
|---|---|---|
| capitalization | `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes`, `InternalComputePostprocessingMode` | "Eigenmodes", "PostProcessing"; internal functions private (`_...`) |
| geometric names | `GetNodesInCube(pMin, pMax)` takes a box | `GetNodesInBox` |
| numbers of modes | `nModes` (`ComputeEigenmodes`), `nEigenModes` (HCB) | `nEigenModes` |
| materials | `youngsModulus, poissonsRatio, density`, `materials` dicts, `KirchhoffMaterial` | `material=` (an item, its dict, or `{elementSetName: material}`) |
| reference frame | `positionRef`, `rotationMatrixRef`, `referencePosition` | `referencePosition`, `referenceRotationMatrix`, `initialVelocity`, `initialAngularVelocity`, as in the `mbs.Create...` functions; `AddObjectFFRFreducedOrder` keeps its arguments (L6) |
| interfaces | `boundaryNodesList` and `boundaryNodesWeights` in parallel | the interface dicts of `GetInterface` (L1) |
| results | stored in the object, returned by some functions | stored and returned |
| backend | separate `...NGsolve` functions | `backend='scipy'` (default) or `'ngsolve'` (L7) |
| verbose | `verbose`, `verboseMode`, `timerTreshold` | `verbose` only |
| errors | differently formatted `ValueError`s | `"FEMmodel.Method: ..."` |

### 1.5 Decisions already taken

These are in internals/femPackage.md:
- **D5:** `KirchhoffMaterial` keeps its name; every function takes material items.
- **D7:** no added dependency. No `meshio`, `gmsh` or `pypardiso`; the importers are parsers of the package.
- **D8:** no `rotordynamics.py` in `exudyn.FEM`; the gyroscopic matrix stays in CMS.py. The Campbell diagram of a
  `FEMmodel` is computed by `exudyn.analysis.rotordynamics`, which `FEMmodel.ComputeCampbellDiagram` calls
  (internals/analysisPackage.md, decision 8; with L9).
- **D10:** a VTU export is an option, not planned.
- **D12:** SciPy is required by `exudyn.FEM`.

Taken on 2026-12-07 and in internals/femPackage.md since L0: `FEMmodel` takes the place of `FEMinterface`, which
is deprecated as a whole (L0).

---

## 2. Tier 1: the linear CMS chain

### L0. `FEMmodel`, and `FEMinterface` as its deprecated subclass

**Why:**
- The breaking part of tier 1 is small: about eight names in five functions, plus the three `...NGsolve`
  computations. But it lies in the largest functions (the HCB modes, the NGsolve path), and about 30 functions follow
  in tiers 1-4.
- Deprecating per argument would leave the alias handling in all of them until 2031, removed one by one.
- With L0, all old signatures live in one file, which is deleted in 2031 in one commit. The name also stops clashing
  with `fem.interfaces`, the interfaces of the HCB modes.
- The evaluation of the options is in `tmp/FEMinterfaceDeprecation.md` (not published).

**Structure:**

```python
class FEMmodel(_MeshMixin, _ImportMixin, _NGsolveMixin, _CMSMixin):   #FEMcore.py; the conventions of section 1.4
    ...

class FEMinterface(FEMmodel):                                          #FEM/legacy.py; removed in 2031
    def __init__(self):                                                #one DeprecationWarning per session,
        ...                                                            #CODING_STYLE.md section 10.5, since 1.15
        super().__init__()
    def ComputeHurtyCraigBamptonModes(self, boundaryNodesList, nEigenModes, ..., boundaryNodesWeights=[],
                                      verboseMode=False, timerTreshold=10000):   #the old signature, converted
        return super().ComputeHurtyCraigBamptonModes(interfaces=..., nEigenModes=nEigenModes, verbose=...)
    #the same for ComputeEigenmodes(nModes), ComputeEigenModesWithBoundaryNodes, GetNodesInCube,
    #InternalComputePostprocessingMode, and the three ...NGsolve computations as wrappers of backend='ngsolve'
```

**Rules:**
- **The data and the file format do not change.** They belong to `FEMmodel`; L5 only adds fields.
  - `LoadFromFile` reads every old file into both classes.
  - The consumers (`mbs.CreateFFRFReducedOrderObject`, `ObjectFFRFreducedOrderInterface`, `ObjectFFRFinterface`,
    `nonlinear.CreateSolidFEM`, `CMSObjectComputeNorm`) test `isinstance(fem, FEMmodel)` and take both classes.
- **`FEMinterface` only converts.** It overrides the functions whose name or arguments changed, maps them to
  `FEMmodel`, and holds no computation of its own. An old script gets the results of `FEMmodel` to rounding, and it
  inherits the new functions as well.
- **The warning** names `FEMmodel` and the changed arguments. It comes once per session, at `FEMinterface()`.
- **The library uses no deprecated name.** All models, examples, notebooks and the manual move to `FEMmodel` in the
  same step: 101 files create a `FEMinterface()` today (32 examples, 66 test models, 3 mini examples), which is
  scripted. The reference values stay.
- `FEMmodel` is exported by `exudyn.FEM`. `FEMinterface` stays in `__all__` until 2031.

**Test:** a test model that uses the deprecated names on purpose (maintainer 2026-12-07: a deprecation is tested until it
is removed; CODING_STYLE.md section 10.5), `femInterfaceLegacyTest.py`: the old signatures give the results of
`FEMmodel`, the warning comes once and every use is counted, a file of `FEMinterface` loads into `FEMmodel`, and
`mbs.CreateFFRFReducedOrderObject` takes a `FEMinterface`. `test_femPublicInterface.py` keeps checking the signatures of
`FEMinterface` against 1.13.6.

**Built 2026-12-07 (#3929):**
- `ComputeHurtyCraigBamptonModes(interfaces, nEigenModes, ...)`: the signature of L1 with the present algorithm; an
  interface is a node list (equal weights) or a dict with `'nodes'` and `'weights'`, e.g. of `GetInterface`; for
  FlexibleIE/PolynomialIE a dict of `GetInterface` brings its fields, `interfaceFields` computes them for all. The
  sparse algorithm of L1 follows.
- The three `...NGsolve` functions stay in `FEMmodel` until L7, with `nEigenModes` and `interfaces`;
  `FEMinterface` keeps their old arguments.
- `@Deprecated` decorates a class as well (deprecationModel, `exudev scripts`, the list of deprecations).
- `mbs.CreateFFRFReducedOrderObject(femInterface=...)` and `ObjectFFRFreducedOrderInterface(femInterface)` keep their
  argument name (option C: no change for users).

### L1. Hurty-Craig-Bampton on interface dicts, sparse, one factorization

**Today:**
- The static modes of all computation modes come from the saddle-point system $[[\mathbf{K}, \mathbf{C}^\mathrm{T}],
  [\mathbf{C}, \mathbf{0}]]$ with `factorized`, but the constraint matrix $\mathbf{C}$ is built dense.
- The eigenmodes take the null space of the constraints by a dense SVD per interface.
- `eigsh` (shift-invert) factorizes again, without a start vector.
- The function is about 400 lines.
- `GetInterface` is called inside it and stored in `fem.interfaces`, but the input is still `boundaryNodesList` plus
  `boundaryNodesWeights`.

**Method:**
- **Constraint rows:** each interface gives sparse rows $\mathbf{C}_k$:
  - 6 for RBE2/RBE3: the weighted mean translation and rotation;
  - 6 plus the field amplitudes for FlexibleIE/PolynomialIE.
- **Static modes:** from the saddle-point system with one sparse LU.
- **Fixed-interface eigenmodes:** from the same system with the interface conditions as constraints. No null-space SVD
  is needed: shift-invert with the saddle-point factorization as `OPinv` (projected by the constraints).
- **One factorization** serves both. The start vector `v0` is fixed, so results repeat.
- The basis is assembled and mass-orthonormalized as today.

**Interface:**

```python
fem.ComputeHurtyCraigBamptonModes(interfaces=None, nEigenModes=8,
    computationMode=HCBstaticModeSelection.RBE2, excludeRigidBodyMotion=True,
    useSparseSolver=True, backend='scipy', verbose=False,
    ) -> modeBasis   #stored in fem.modeBasis, fem.eigenValues, fem.interfaces
#FEMinterface keeps the old signature (boundaryNodesList, nEigenModes, ..., boundaryNodesWeights, interfaceFields,
#verboseMode, timerTreshold) and converts it to this one (L0)
```

- `interfaces` is a list of the dicts of `GetInterface(nodeList, weights, fields)`, or of plain node lists, which are
  converted.
- A dict may carry its own `'type'` (RBE2, RBE3, FlexibleIE, ...) to mix interface types in one basis (decision P2).

**Internal helpers** (the 400 lines split):
- `_InterfaceConstraintRows(interface)`
- `_StaticModes(factorization, C)`
- `_FixedInterfaceModes(factorization, C, nEigenModes)`
- `_AssembleBasis(...)`

**Tests:**
- The present HCB tests unchanged to rounding.
- An interface of 5000 nodes: time and memory against the dense code.
- The same results twice in one run.

Built 2026-12-07 (#3934, #3931): `FEM/linearAlgebra.py` holds `_Factorize` (SuperLU; a symmetric CSR matrix factorized as
its transpose, as `eigsh` does, so that the eigenvectors stay those of before to the bit), `_SaddlePointSolve` and
`_SmallestEigenvalues` (shift-invert about 0 from the fixed start vector, optionally with the constraints of a
saddle-point solve; dense `eigh` for small systems). A sparse LU of the whole saddle-point matrix fills in along the
dense constraint rows of a large interface (139 s for 5041 nodes); `_SaddlePointSolve` factorizes K plus springs on
three nodes, which hold the rigid motion, and takes the constraint rows and the springs by the Schur complement of
their few columns (9.4 s). The constraint rows are scaled to the stiffness: unscaled, the LU loses digits, the
eigenvalues were 1e-10 off and the static modes of before fulfilled their constraints only to 1e-8. RBE3 against the
code of before: 441 interface nodes 0.3 s and 0.01 GB against 6.7 s and 1.0 GB, 1681 nodes 2.0 s against out of
memory. RBE2: one factorization of Kii for the static modes and the eigenmodes. The function is split into
`_InterfaceNodesAndWeights`, `_CheckInterfaceRotation`, `_RigidInterfaceMapping`, `_InterfaceConstraintRows`,
`_FixedBoundaryModes` and `_ConstrainedInterfaceModes`. The dense solver kept storing all eigenvalues until #3935.

P2 built 2026-12-07 (#3938): `_InterfaceTypes` reads the `'type'` of each dict (a member or its name, else
`computationMode`); one type for all takes the code of that type, unchanged. Different types go to
`_MixedInterfaceModes`: the coordinates of the RBE2/PolynomialIE nodes are eliminated (prescribed by the rigid motion
and fields of their interface in its static modes, zero elsewhere - the RBE2 elimination, not constraints with extra
unknowns), the RBE3/FlexibleIE rows act on the other coordinates, and `_SaddlePointSolve` of those serves all static
modes and the eigenmodes. Called with one type, it reproduces the code of each of the four to 1e-14 (pytest
`test_femMixedInterfaces.py`). `fem.interfaces` holds all interfaces with their `'type'` as a name.

### L2. Node selection and weights, vectorized

`GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInBox`, `GetNodesOnCylinder`, `GetNodesOnCircle`: each one numpy
expression on the node array, same signatures and results. `GetNodesInCube` is the deprecated name of `GetNodesInBox` (FEMinterface).
`GetNodeWeightsFromSurfaceAreas` is vectorized with `np.add.at` over the triangles. Test: the present results and a
timing on 10^6 nodes.

Built 2026-12-07 (#3932): one numpy expression per function selects the candidates within the tolerance plus a margin of rounding, and each candidate is checked by the expression of the single node, so that the nodes are the same to the bit; the weights take the triangles of the interface by one mask and add their areas in the order of before (no `np.add.at`, whose sums could differ in the last bit). On 10^6 nodes a plane takes 0.02 s against 1.5 s of the loop. `GetNodesOnLine` takes its tolerance.

### L3. Postprocessing (stress and strain) modes in C++

**Today:**
- Tet4: a Python loop over elements and modes with a multiprocessing pool.
- Tet10: vectorized in numpy (all ten nodes).
- NGsolve: a variant of its own.
- `ObjectSolidFEM` computes `StressLocal`/`StrainLocal` at the nodes, averaged over the elements of a node, but only
  for the state of the system.

**Method:** a stateless function on the element kernel, for a matrix of displacement fields, parallel over modes.

```python
out = exudyn.cFEM.MeshNodalOutputs(positions, elements, displacementFields, material,
                                              outputVariableType=exu.OutputVariableType.StressLocal,
                                              numberOfThreads=0)
# positions n x 3, elements e x 4 or e x 10 (C3D4/C3D10 order), displacementFields 3n x m
# returns n x 6m, the layout of fem.postProcessingModes['matrix']
fem.ComputePostProcessingModes(material=None, outputVariableType=..., backend='cpp')   #'ngsolve' as L7
```

- `material=None` takes the material per element set from `fem.metaData` (L5).
- This replaces `_Tet4`, the pool and the numpy Tet10 code.
- Test: against `ComputePostProcessingModesNGsolve` (TET4 exact, TET10 at the corners) and against
  `ObjectSolidFEM.StressLocal` at the state of one mode.

Built 2026-12-07 (#3939): `src/Pymodules/PySolidMeshOutputs.h`, header only, included by Pybind_manual_classes.cpp;
`StrainOrStressAt` of Solids/SolidKernel.h with `linear=true`, the material from its item dict by a `MainMaterial`
on the stack (SolidUser refused: its user function needs the object); a list of materials with `elementMaterials`, so
that a node on the border of two element sets averages the stresses of both materials; threads of its own over the
fields (the GIL released), as the raytracer. `ComputePostProcessingModes(material=None, outputVariableType,
numberOfThreads=0)`; `backend` comes with L7, which adds the second one. Against the Python code of before 1e-15 (Tet4
and Tet10; on a small block 0.001 s against 0.078 s for Tet4, 0.002 s against 0.008 s for Tet10); against `ObjectSolidFEM` StressLocal/StrainLocal in the state of each
mode 1e-13, also per element set at the inner nodes of a set (test model postProcessingModesTest.py); the comparison
with NGsolve was not made (NGsolve is not in the environment of the suite). `_Tet4`, `_Tet10NodalStrainModes` and the
pool are removed; `FEMinterface.InternalComputePostprocessingMode` calls the C++ function.

### L4. Surface extraction and node weights in C++

```python
surf = exudyn.cUtilities.SolidMeshSurface(elements)   #faces of one element only, by hashing the sorted corners
# returns dict: 'trigs' (outward), 'trigs6' (TET10), 'elementFaces' ([element, face] rows), 'patches' (connected sets)
weights = exudyn.cUtilities.SurfaceNodeWeights(positions, trigs, nodeList)   #internals/femPackage.md section 3
```

- One implementation for `VolumeToSurfaceElements` and `_SolidElementsSurface`. Today these are two Python codes;
  `VolumeToSurfaceElements` is linear in time since #3753.
- The connected patches are candidates for interfaces, e.g. cylindrical bores.
- Measure first: if `VolumeToSurfaceElements` is fast enough, L4 is only the merge of the two Python codes plus the
  patches. C++ only when the timing asks for it.
- **Measured 2026-12-09** (#3994, `tools/benchmarks/femFactorizationTiming.py`, Tet10 blocks, Ryzen 9 9950X):
  `VolumeToSurfaceElements` 0.035 / 0.23 / 0.50 s and `_SolidElementsSurface` 0.13 / 0.68 / 1.7 s at 54k / 212k / 471k
  coordinates (12k / 49k / 111k elements), against 1.1 / 5.4 / 11.7 s for the mass and stiffness matrices of the
  same mesh. Both are linear and take less than 5 % of the matrices. **No C++ needed:** L4 is the merge onto the
  code of `VolumeToSurfaceElements` (3-4 times faster than `_SolidElementsSurface`) plus the patches.

Built 2026-12-09 (#3999): one numpy implementation `_SolidMeshSurface` in mesh.py for `VolumeToSurfaceElements`,
`CreateSolidFEM` and the Hex20 warning, the triangles unchanged to the bit and 10-20 times faster; the patches as
`GetSolidSurfacePatches(elementSet, featureAngle)`, the faces as `GetSolidSurfaceFaces`. No C++.

### L5. The data of the `FEMmodel`

- `nodes` has exactly one `'Position'` set. This is documented and checked where the mesh is set, not in every
  function.
- `surfaceSets`: faces as `[element, face]` rows, the form of `GetSolidElementFaces` and of `convectionFaces` of
  `ObjectSolidFEM`. Used for pressures (through `GetSolidElementFaceNodes`), ties and interfaces.
- `GetNodeSet(name)`, `GetElementSet(name)`, and set operations (union, intersection, difference).
- `metaData`: units (SI), the source file, the material per element set. The importers (S1) and `CreateSolidFEM`
  fill and read it.
- One file holds a reduced body: mesh, sets, modes, reduced matrices, stress modes, interfaces and `metaData`
  (`GetDictionary`/`SaveToFile` write `interfaces` and `metaData` already); `surfaceSets` are added to it.
- `CreateLinearFEMObjectGenericODE2` stays. Its relation to `ObjectSolidFEM` with `linearKinematics` (constant
  element stiffness since #3857) is documented.
- `CMSObjectComputeNorm` is extended to `ObjectSolidFEM`.

Built 2026-12-07 (#3930): `AddNodeSet(name, nodeNumbers, weights, boundary)`, `AddElementSet`, `AddSurfaceSet`, `GetNodeSet`, `GetElementSet`, `GetSurfaceSet`, `CombineSets(name, setNames, operation, kind)`; the numbers sorted and unique, the element numbers and faces relative to all elements; `SetMaterial(material, elementSet)` and `GetMaterial` with `metaData['materials']` as `[{'elementSet': '' or name, 'material': dict}]`, filled by `ComputeMassAndStiffnessMatrices` and read by it and by `CreateSolidFEM` without a material; `metaData['units']`; the `Position` check in `SetWithDictionary`. `CreateFFRFReducedOrderObject` names its markers after the boundary node sets only. The importers fill the sets with S1 and S2 (RG15.7.10).

### L6. One function for the reduced body

`mbs.CreateFFRFReducedOrderObject(...)` is the function, and it takes a `FEMmodel`, so it also takes a
`FEMinterface`. `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder` calls the same code and keeps its
signature, `positionRef` and `rotationMatrixRef` included. It is not deprecated: users who want the new names use the
`mbs` function. The interface class keeps the data (the reduced matrices, the invariants) for the user-function path
(D6). `ObjectFFRFreducedOrderInterface` and `ObjectFFRFinterface` are not deprecated.

Checked 2026-12-07 (#3933): `CreateFFRFReducedOrderObject` builds the body with `AddObjectFFRFreducedOrder` and adds the
markers; one code, tested in femModelSetsTest.py.

### L7. NGsolve as a backend

- `ImportMeshFromNGsolve` stores the NGsolve objects (`fes`, the forms) privately in the `FEMmodel`.
- `ComputeEigenmodes(..., backend='ngsolve')`, `ComputeHurtyCraigBamptonModes(..., backend='ngsolve')` and
  `ComputePostProcessingModes(..., backend='ngsolve')` use them. They raise a clear error when the mesh was not
  imported from NGsolve or NGsolve is missing.
- In the HCB modes NGsolve provides the factorization and the eigensolver; the interfaces are those of L1. All
  interface types then work with NGsolve.
- The `...NGsolve` functions of `FEMinterface` call these (L0).

Built 2026-12-09 (#3988): `backend='native'` (default) or `'ngsolve'` on `ComputeEigenmodes`, `ComputeHurtyCraigBamptonModes`
and `ComputePostProcessingModes`; `'native'` and not `'scipy'`, as the stress modes of the native backend are C++.
- The eigenmodes and the HCB modes run the code of L1 with the sparse Cholesky factorization of NGsolve
  (`linearAlgebra._NGsolveFactorize`, a scipy matrix by `CreateFromCOO`, the solves with a `MultiVector`); the
  eigensolver stays ARPACK over this factorization, not PINVIT: the constraint rows of RBE3/FlexibleIE need the
  saddle-point solve, and PINVIT with 40 iterations from a random start was not converged (8 percent off on a coarse
  mesh, different in each run, its fixed shift `K + 1e6 M` depends on the units). So all interface types and ties work,
  for any mesh - the forms of NGsolve are not needed -, and the results are those of `'native'` to 1e-12 (fixed
  nodes) or 1e-8 (the free modes, which `'ngsolve'` shifts on the negative axis while `'native'` factorizes the
  singular K); 4 to 5 times faster on 70000 coordinates (Tet10, 23000 nodes: 25 s against 5 s), slower below about
  1000 coordinates. The threads of NGsolve (`TaskManager`, 3 ms to start) are used for the factorization, the solves
  of many right-hand sides and the single solves of the eigensolver from 10000 coordinates on.
- The stress modes set the strains or stresses into the nodal space of the `fes` of `ImportMeshFromNGsolve`, which keeps
  `fes` and the node array in `_ngsolve` (a `ValueError` once the nodes are replaced: `Transform`, `Merge`,
  `LoadFromFile`); against the C++ code 5e-16 (Tet4) and 1.5e-14 (Tet10), 20 times slower.
- `ImportMeshFromNGsolve` stores its materials (`SetMaterial`, per element set with several), for `material=None`;
  the regions of one material name are one element set (NGsolveFFRF.py has two regions 'filling', which gave two sets
  of one name).
- The three `...NGsolve` functions stay in `FEMmodel` as wrappers of the backend, not only in `FEMinterface` as P1
  says: all NGsolve examples call them on a `FEMmodel`. Deprecated 2026-12-09 (#3993, removed in 2031 with `FEMinterface`),
  as `excludeRigidBodyMotion`; the examples call the backend.

### L8. A factorization of Exudyn's sparse solvers, measured first

pypardiso is not taken (D7). Exudyn loads MKL PARDISO at run time when MKL is installed
(`exu.special.solver.PardisoInfo()`, internals/sparseSolvers.md) and has Eigen's SparseLU.

1. **Timing first:** SuperLU, NGsolve, EigenSparse and PARDISO on 50k, 200k and 500k coordinates, for the static
   modes and the shift-invert eigensolve.
2. **If the factorization dominates:**

```python
F = exudyn.solver.SparseFactorization(K, solverType=exu.LinearSolverType.EigenSparse)   #name: decision P4
X = F.Solve(B)     #many right-hand sides; used in L1 and as OPinv of eigsh
```

Until then, and as its seam, the factorization and the eigenvalue problems of `exudyn.FEM` go through one private
module, `FEM/linearAlgebra.py` (P4); L8 adds Exudyn's solvers there. This goes with revision1.15 step RG5.9. The static modes need $6 n_\mathrm{interfaces}$ solves, the modal
derivatives of N1 many more, so the factorization is the central cost and is reused.

**Measured 2026-12-09** (#3994, `tools/benchmarks/femFactorizationTiming.py`; Tet10 block 2 x 1 x 1 clamped at
x = 0, steel; Ryzen 9 9950X, 16 cores, 61 GB; scipy 1.18.1, NGsolve 6.2.2608, MKL of Anaconda; each case in its own
process, stopped above 16 GB or 600 s). Seconds; the free coordinates 52,920 / 209,088 / 465,948:

| solver | factorization | 12 solves | eigensolve (20 modes, 100 solves) | peak memory |
|---|---|---|---|---|
| SuperLU (scipy `factorized`, backend native) | 27.7 / above 16 GB / above 16 GB | 0.52 / - / - | 35.0 / - / - | 2.0 GB / - / - |
| NGsolve sparse Cholesky (backend ngsolve) | 2.1 / 20.9 / above 16 GB | 0.45 / 2.8 / - | 6.7 / 45.3 / - | 1.2 / 8.0 GB / - |
| EigenSparse (SparseLU, static solve) | 20.6 / above 16 GB / above 16 GB | 0.09 (1 solve) / - / - | - | 3.9 GB / - / - |
| PardisoMKL, Exudyn's defaults (minimum degree) | 6.8 / 151.4 / above 16 GB | 0.11 (1 solve) / 0.92 / - | - | 2.2 / 12.9 GB / - |
| PardisoMKL with METIS (`pardiso.parameters = {1: 2}`) | 2.9 / 36.4 / not run | 0.07 / 0.44 (1 solve) / - | - | 1.8 / 8.7 GB / - |

- The factorization dominates: the 12 solves of the static modes cost 2-13 % of it, the eigensolve 1.3-3.2 times it.
- SuperLU, today's native backend, and EigenSparse end between 50k and 200k coordinates, by memory and time
  (SuperLU with `permc_spec='MMD_AT_PLUS_A'` 17.6 s at 50k: better, not enough).
- At 466k coordinates every case stopped above 16 GB, partly because the mesh and the Python assembly of K and M
  already take 11 GB.
- **L8 is needed**, because the native backend has no factorization beyond about 100k coordinates without NGsolve. It
  goes through PARDISO with the nested dissection (METIS) and, for the symmetric K and saddle-point systems, the
  symmetric matrix types (2, -2). Exudyn uses type 11 (unsymmetric) and minimum degree today, 2-4 times slower than
  METIS here. EigenSparse (SparseLU) is no candidate; a Cholesky of Eigen (SimplicialLLT) was not measured, as
  `EigenSparseSymmetric` is not available in the static solver. Without MKL, the fallback is SuperLU up to about
  50k coordinates, with NGsolve recommended above.

**Built 2026-12-09** (RG15.7.22, #3998; internals/sparseSolvers.md section 3): `exudyn.solver.SparseFactorization(A,
symmetric, positiveDefinite, parameters)`, `Solve(B)`, `Factorize(A)` and `Info()`, PARDISO only (`solverType` keeps
the place for others), METIS and `iparm[7] = 0`; in `exudyn.FEM` selected by `backend='pardiso'` of
`ComputeEigenmodes` and `ComputeHurtyCraigBamptonModes`, whose backend chooses the factorization (the maintainer
2026-12-10; first an argument `linearSolver` of its own, #4004); not in `ComputePostProcessingModes`, whose `backend`
chooses the space of the stresses. Type 2 for $K_{ii}$, $K + U U^T$ and
the negatively shifted free mesh, -2 for a positive shift. 53k / 209k / 466k coordinates: factorization 0.67 / 6.4 /
28.4 s, eigensolve 2.6 / 18.1 / 61.2 s, 1.4 / 5.3 / 11.1 GB. The default path, SuperLU, orders by
`permc_spec='MMD_AT_PLUS_A'` now: 21.7 instead of 32 s at 53k, and 209k is reached (360 s, 10.4 GB).

### L9. Modal tools and a tested Campbell diagram

- **Modal tools:** MAC, participation factors and effective masses, the check of mass orthogonality, the modal
  damping matrix and the mode tracking are functions on matrices of `exudyn.analysis.modal`
  ([internals/analysisPackage.md](../internals/analysisPackage.md)). Here come the `FEMmodel` methods that call them with the
  matrices of the mesh or of the reduced body, e.g. `fem.ComputeModalDampingMatrix(dampingRatios)`, which stores
  `dampingMatrixReduced` (today Rayleigh only), and the rigid-body directions built from the node positions.
- **Static check** of a reduced model against the full matrices: the static response to interface loads.
- **Campbell diagram:**
  - `ComputeCampbellDiagram` has a dense and a sparse (`eigs`) branch and no test.
  - Add a test against the analytic splitting of a disk rotor, and mode tracking by MAC between speeds
    (`TrackModes` of `analysis.modal`).
  - `GetGyroscopicMatrix` uses `np.dot` on a sparse matrix; replace it by `@`.
  - The reduced version is R5.

The FE parts in CMS.py, as `FEMmodel` methods.

Built 2026-12-08 (#3941): `GetRigidBodyDirections(center)`, `ComputeModalMasses(directions)`,
`CheckMassOrthogonality(tolerance)`, `ComputeMAC(modes)` on the mass matrix and `modeBasis`; `CheckStaticResponse(forces,
fixedNodes)`, the full static solution against the one in the span of the modes that hold the fixed nodes (the null
space of their rows); modal damping as `dampingRatios` of `AddObjectFFRFreducedOrder` and
`CreateFFRFReducedOrderObject` (on the eigenmodes of the reduced matrices, added to Rayleigh), not a method of the
`FEMmodel`, as the reduced matrices are built there. `ComputeCampbellDiagram`: the sparse branch shifted on the
negative real axis (ARPACK did not converge at speed 0 on the Jordan blocks of a free mesh), one frequency per
eigenvalue pair (the distinct values merged equal frequencies, the rows differed in length), dense and sparse agree to
1e-6; the analytic check is the whirl of the free translations at the speed. Mode tracking by `TrackModes` comes with
decision 8 (RG13.18.5.4), when the function calls `exudyn.analysis.ComputeCampbellDiagram`. The eigenvalues are those of
the computed modes for both solvers (#3935, RG15.7.15).

### L10. Conventions and aliases (merged into L0)

The table of section 1.4 is applied to the existing functions by L0, without aliases in `FEMmodel`:
- `ComputeEigenModesWithBoundaryNodes` becomes `ComputeEigenmodesWithBoundaryNodes`;
- `GetNodesInCube` becomes `GetNodesInBox`;
- `verbose` replaces `verboseMode`;
- `material=` everywhere.

The old names stay in `FEMinterface`. The conventions of functions that L1, L3 and L7 rewrite come with those steps.

### L11. The deprecation of `KirchhoffMaterial`

D5: the name stays, the class is deprecated in 1.14.x. The warning with the expiry year (2031) is not yet in
`ngsolveInterface.py`. It comes once the material items cover all its uses, in particular the several regions of the
NGsolve import.

Done 2026-12-09 (#3995): every use in the library, the examples and the tests was the material of the stress modes,
which a `MaterialSolidBasic` covers (one material), `{name: material}` or `material=None` (the materials of
`ImportMeshFromNGsolve`, per region) for several regions, both backends. `KirchhoffMaterial` is the deprecated subclass
of the private `_KirchhoffMaterial`, which the library uses inside without a warning; its methods (`Strain2Stress`,
`LameParameters`, ...) are used by no example.

---

## 3. Tier 2: mesh sources, substructures, free interfaces

### S1. The Abaqus parser completed

**Today:** `ImportFromAbaqusInputFile` reads the nodes and **one** `*Element` block (C3D4, C3D10 (+H, MH, HS),
C3D8(R), C3D20(R)) of one part, and the surface triangles.

**Missing:**
- several blocks and types;
- `*Nset`, `*Elset` (with `generate`), `*Surface` into `surfaceSets` (L5);
- several instances with `*Assembly` transformations;
- `*Include`;
- C3D6/C3D15;
- `*Material`/`*Elastic`/`*Density` as material items per element set in `metaData`.

`*MATRIX OUTPUT` with constrained nodes or rotational DOFs needs the DOF mapping.

Built 2026-12-08 (#3943): the first two - a keyword parser (`_AbaqusKeywords`: keyword, options, data lines), every
`*Element` block of the part or instance one entry of `elements` (the element numbers of the sets count the blocks in
the order of the file), labels of any order mapped, `*Nset`/`*Elset` with `generate` and set names in the data,
`*Surface` of type ELEMENT from element sets or labels with S1... as the local faces 0... (the numbering of
`GetSolidElementFaces` and of `VolumeToSurfaceElements` for hexahedra), the sets and surfaces of the assembly that
refer to the instance; internal sets only through the surfaces.

Built 2026-12-08 (#3946): instances, *Include and the wedges. `typeName='Assembly'` reads every `*Instance` in the
order of the file - its own mesh, else that of its part - with the keys `instance.label` and `instance.set` (the
names as in Abaqus), placed by `_AbaqusInstancePositions` (the translation of the first data line, then the rotation
of the second about the axis from a to b, in degrees, as Abaqus applies them); the sets of the assembly by their
`instance=` or by `instance.name` in the data. The instances are not joined (`MergeCoincidentNodes`, `TieSurfaces`).
`typeName='Instance'` is placed as well. `_AbaqusKeywords` puts the keywords of the file of `*Include` (relative to
the including file) in its place, their lines named `file:line`. C3D6 and C3D15 are `Wedge6` and `Wedge15`; their
faces S1 to S5 (two triangles, three quads) are in `VolumeToSurfaceElements`, oriented with the other types by
`_OutwardFaces`. Left: the materials (RG15.7.10.3).

Built 2026-12-08 (#3951): the reader in `FEM/importAbaqus.py`. `*Material` with isotropic `*Elastic` and `*Density`
(other sub-keywords skipped) assigned by `*Solid Section` as `MaterialSolidBasic`: one material of the mesh if one
material covers all elements, else one per element set, an internal set of a section added as an element set. The
node labels in `metaData['nodeLabels']` (`instance.label` for an assembly) map `*MATRIX OUTPUT, FORMAT=MATRIX INPUT`
(node, direction, node, direction, value); `FORMAT=COORDINATE` by the equation numbers, with a `dofMapping` where
equations are left out; one written triangle is made symmetric.

### S2. gmsh, Ansys `.cdb`, Matrix Market

Built 2026-12-08 (#3953): `ImportFromGmsh` in `FEM/importGmsh.py`: `$Nodes`, `$Elements` by entity blocks, the
physical groups through `$Entities`; each block of solid elements one entry of `elements`; the mid nodes of Tet10,
Hex20 and Wedge15 permuted to the order of Abaqus; a group of volumes an element set, of surfaces a surface set (the
faces found by their corners) and a node set, of points or curves a node set. Built 2026-12-08 (#3957):
`ImportFromAnsysArchive` in `FEM/importAnsys.py`, with the readers of the Ansys text exports: the fixed-width blocks
by their format lines, the degenerate bricks as wedges, pyramids and tetrahedra, `CMBLOCK` as node and element sets,
the isotropic materials of `MP`/`MPDATA`; one entry of `elements` per element type.

- **gmsh `.msh` version 4 ASCII:** nodes, tetrahedra, and physical groups as sets.
- **Ansys `.cdb`:** `NBLOCK`/`EBLOCK`, and the components as sets.
- **Matrix Market:** through `scipy.io.mmread`.
- Each is a parser of the package (D7). Further formats (Nastran bulk, MED, binary) are left to the user's
  conversion, e.g. to Abaqus `.inp`.

```python
fem.ImportFromGmsh(fileName, verbose=False)        #fills nodes, elements, nodeSets/elementSets from physical groups
fem.ImportFromAnsysArchive(fileName, verbose=False)
```

### S3. NGsolve-free sister examples

`NGsolveCMStutorial.py` and `CMSexampleCourse.py` each get a sister without NGsolve:
`CreateBlockMesh` or an Abaqus/gmsh file, `ComputeMassAndStiffnessMatrices`, the same modes. The demos
`flexBodyDemoSlidingRails.py` and `flexBodyDemoTiedBodies.py` already run without NGsolve.

### S4. Merged meshes and ties

- **Today:** two reduced or solid bodies are joined at interfaces by `ObjectJointInterface` (Lagrange multipliers,
  poses and field amplitudes) and `ObjectConnectorInterfaceSpringDamper` (an elastic layer integrated over the
  interface) - internals/interfaceElements.md. This covers ties between bodies in the multibody model.
- **Missing, on the level of the mesh before the reduction:**
  1. `fem.MergeCoincidentNodes(tolerance)`, and `fem.Merge(otherFem, tolerance)`: parts meshed separately with matching
     faces become one mesh.
  2. A surface tie of non-matching meshes (as Abaqus `*TIE`). Each node of the slave surface is projected onto the
     master faces, $\mathbf{u}_s = \sum_k N_k(\xi_s, \eta_s)\,\mathbf{u}_{m,k}$. The tie acts on the matrices by
     $\mathbf{u} = \mathbf{T}\tilde{\mathbf{u}}$, $\tilde{\mathbf{K}} = \mathbf{T}^\mathrm{T}\mathbf{K}\mathbf{T}$,
     so that one reduced body is built from several parts:

```python
fem.TieSurfaces(slaveSurfaceSet, masterSurfaceSet, tolerance)   #eliminates the slave nodes from M, K
```

Built 2026-12-08 (#3944): item 1 - `Merge(otherFem, tolerance=None)` (nodes and element lists appended, the sets
shifted, names must differ, the matrices block-diagonal, the materials kept only if equal, returns the new numbers of
the nodes of both) and `MergeCoincidentNodes(tolerance)` (cKDTree pairs, connected components, numbered by their
first node; the elements, node sets with summed weights and the matrices by T^T M T; an element whose nodes merge
raises). Both delete the modes, as they refer to the separate nodes.

Item 2 decided 2026-12-08 (maintainer): eliminating the slave nodes from M and K would break the convention of the
`FEMmodel` that the rows of the matrices are the coordinates of all nodes (the modes, the sets, the drawing and the
markers rely on it), so the tie is a set of constraint rows C u = 0 (u_s - sum N_k u_m,k = 0) in the solves, not an
elimination u = T u~ inside each of them.

Built 2026-12-08 (#3945): `TieSurfaces(slaveSurfaceSet, masterSurfaceSet, tolerance=1e-6)` stores per tie the slave
nodes (the nodes of the slave faces that are not nodes of the master faces), the nodes of their master face and the
shape functions there (Tet4 linear, Tet10 the six quadratic ones) in `fem.ties`, saved with the `FEMmodel`. The
master face of a slave node: the candidates of a cKDTree of the face centers, the projection on the plane of the
corners clamped into the triangle, the nearest; a node farther than tolerance raises. `_TieConstraintMatrix` gives
the rows on all coordinates. The solves: `ComputeEigenmodes` and the free modes of `ComputeHurtyCraigBamptonModes` by
`_TiedEigenmodes`, the saddle-point matrix of K - sigma M with sigma = -1e-6 max(diag K)/max(diag M) (a free tied body
is singular at 0 also with the constraints) and `_SmallestEigenvalues(sigma=...)`; `ComputeEigenmodesWithBoundaryNodes`
and `CheckStaticResponse` on the inner coordinates (the rows zero there dropped), unshifted; the interfaces of
`ComputeHurtyCraigBamptonModes` take the path of interfaces of different types, `_MixedInterfaceModes`, whose
saddle-point matrix gets the tie rows after those of the averaging interfaces, their part on the rigid interfaces
prescribed in the static modes. The parts are separate in K, so `_ComponentAnchors` anchors each connected component of
the nodes in K for `_SaddlePointSolve`. The dense solver, `ComputeCampbellDiagram` (on the matrices), the NGsolve
functions, `Merge` and `MergeCoincidentNodes` raise with ties.

### S5. Free-interface bases and the mean-axis frame

Users name inertia relief, Herting, Rubin and the mean-axis frame as the component mode synthesis features of
commercial codes that Exudyn lacks (maintainer 2026-11-30).

**Today:**
- `ComputeHurtyCraigBamptonModes` gives fixed-interface modes with the frame at interface 0
  (`excludeRigidBodyMotion=True`).
- `ComputeEigenmodes` gives free-free modes.
- Built (RG15.7.14): `ComputeInertiaReliefModes(loadVectors, appendToBasis=True)`,
  `ComputeFreeInterfaceModes(interfaces, nEigenModes, computationMode=RBE3, useSparseSolver=True, interfaceFields=())`
  and `CheckMeanAxisConditions(modes=None)`, documented in FEMmodes.md, *Reference conditions*. Deviations from the
  interface below: no `support` (the inertia relief is one saddle-point solve with the six rows
  $\boldsymbol{\Phi}_r^\mathrm{T}\mathbf{M}$, which needs none), `useSparseSolver` instead of `backend` (one backend),
  only RBE3 and FlexibleIE interfaces (a rigid interface is not free). Open: `frameOrigin` of
  `CreateFFRFReducedOrderObject`, the momentum check in a simulation.

**Not considered:** the global boundary coordinate formulation (GBCF). Its coordinates are the global poses of the
interfaces and the frame is built from them, so it is a new C++ superelement beside `ObjectFFRFreducedOrder`.

#### What changes where

`ObjectFFRFreducedOrder` computes the full FFRF mass matrix and quadratic velocity vector of any basis
$\boldsymbol{\Psi}$, and `CreateFFRFReducedOrderObject` projects them. The only requirement on the basis is that it
contains no rigid body motion, otherwise the mass matrix would be singular. Therefore:

- **Inertia relief, Herting and Rubin are a mode computation only:** they live in CMS.py, with no change of the C++
  object.
- **The mean-axis frame is a property of the basis**, not of the object.
  - The linearized Tisserand (Buckens) conditions $\boldsymbol{\Phi}_r^\mathrm{T}\mathbf{M}\boldsymbol{\Psi} = \mathbf{0}$
    are linear in the modal coordinates. A basis that fulfills them keeps them for every $\boldsymbol{\zeta}$.
  - The span of the six rigid body modes does not depend on the point they rotate about, so the conditions do not
    depend on the origin of the frame. With the origin at the centre of mass, the translation also decouples from the
    rotation.
  - Such a basis gives $\mathbf{M}_{\Phi_t\Psi} = \mathbf{0}$, and the constant part of $\mathbf{M}_{rf}$ vanishes.
  - Only the exact (nonlinear) Tisserand frame would need constraints in the object; it is not proposed.
- **The frame is no longer at an interface:** joints act on `MarkerSuperElementRigid` or
  `MarkerSuperElementInterface` at the interfaces, not on the reference node. A free-interface example shows the
  difference.

#### The modes

- $\boldsymbol{\Phi}_r$ ($n \times 6$) are the rigid body modes. The mass-orthogonal projector is
  $\mathbf{P} = \mathbf{I} - \mathbf{M}\boldsymbol{\Phi}_r(\boldsymbol{\Phi}_r^\mathrm{T}\mathbf{M}\boldsymbol{\Phi}_r)^{-1}\boldsymbol{\Phi}_r^\mathrm{T}$.
  - It removes from a load the part balanced by the rigid body inertia.
  - $\mathbf{P}^\mathrm{T}$ removes the rigid motion from a displacement.
- $\mathbf{G}_e$ is the flexibility with a statically determinate support. The result does not depend on the choice
  of support, so interface 0 clamped serves.

| basis | content | span |
|---|---|---|
| inertia relief | $\boldsymbol{\Psi}_{ir} = \mathbf{P}^\mathrm{T}\mathbf{G}_e\mathbf{P}\mathbf{F}$ for load vectors $\mathbf{F}$ | static response of a free body |
| Herting | free-interface modes $\boldsymbol{\Phi}_n$ plus $\boldsymbol{\Psi}_{ir}$ of the interface loads | $[\boldsymbol{\Phi}_n,\ \boldsymbol{\Psi}_{ir}]$ |
| Rubin | $\boldsymbol{\Phi}_n$ plus residual attachment modes $\mathbf{G}_{res}\mathbf{F}_b$, $\mathbf{G}_{res} = \mathbf{P}^\mathrm{T}\mathbf{G}_e\mathbf{P} - \boldsymbol{\Phi}_n\boldsymbol{\Lambda}_n^{-1}\boldsymbol{\Phi}_n^\mathrm{T}$ | the same as Herting |

**Herting and Rubin give the same reduced model here.**
- Their residual attachment modes differ by $\boldsymbol{\Phi}_n\boldsymbol{\Lambda}_n^{-1}\boldsymbol{\Phi}_n^\mathrm{T}\mathbf{F}_b$,
  which lies in the span of $\boldsymbol{\Phi}_n$, so the two bases span the same space.
- They differ only in their coordinates, and MacNeal's variant also neglects the residual inertia.
- Exudyn projects the full $\mathbf{M}$, $\mathbf{K}$ and connects by markers, so one computation gives both.
- Interface displacements as coordinates would matter only for assembling substructures by coordinates; Exudyn does
  that by joints.
- Every mode of the table is mass-orthogonal to $\boldsymbol{\Phi}_r$, so these bases give the mean-axis frame at
  once.

#### Interface

```python
fem.ComputeInertiaReliefModes(loadVectors, support=None, appendToBasis=True)
#  loadVectors: 3n x k (unit nodal loads, gravity, a centrifugal field, interface wrenches); support: interface 0 by default
fem.ComputeFreeInterfaceModes(interfaces, nEigenModes, computationMode=HCBstaticModeSelection.RBE3, backend='scipy')
#  free-free modes without the six rigid ones + inertia-relief modes of the six unit wrenches (and fields) per interface,
#  distributed by the weights of the interface dicts (L1); mass-orthonormalized; about 150 lines on the L1 machinery
fem.CheckMeanAxisConditions(basis=None) -> float   #|Phi_r^T M Psi| relative to the norms; documents the frame of any basis
mbs.CreateFFRFReducedOrderObject(..., frameOrigin='centerOfMass')   #shifts the reference position on request
```

**Tests:**
- The free-free frequencies of a beam against the analytic values.
- A body with two interfaces: frequencies with HCB and with the free-interface basis against the full model, both
  free and with the interfaces in joints. The free-interface methods converge slower for interfaces held by joints,
  the fixed-interface methods for free interfaces; this belongs in the documentation of the choice.
- The linear momentum of the elastic part is zero in a simulation with the mean-axis frame.

**Documentation:** the CMS theory section (theoryModal.md) gets the frame (interface-attached or mean-axis), the two
families of bases, and when to choose which.

### S6. Mesh tools

| tool | content | file |
|---|---|---|
| structured meshes | cylinder and tube; extrusion and revolution of a triangulation; TET4 to TET10; refinement | mesh.py |
| mesh checks | inverted and degenerate elements, unused and duplicate nodes, connected components; returns True/False, with `verbose` | mesh.py |
| units | `fem.ScaleGeometry(factor)` for mm-t-s meshes | FEMcore.py |
| load distribution | nodal loads from a pressure on a surface set; modal loads | mesh.py, CMS.py |
| fixed-base reduced bodies | CMS without a floating frame, for foundations and housings: `CreateLinearFEMObjectGenericODE2` with a mode basis, or `ObjectFFRFreducedOrder` on a fixed node | CMS.py |
| hexahedra, wedges | import and surface; the elements are `ObjectSolidElement` (solidElements.md), in one mesh object by S7 | mesh.py |
| thermal | thermal load cases of reduced bodies; temperature fields once the heat equation exists (revision1.15 step RG15.2) | CMS.py |


### S7. `ObjectSolidFEM` of several element types (built 2026-12-12, RG15.11)

Built in the sub-steps RG15.11.1 to RG15.11.5 after the evaluation of RG15.11 (log of revision 1.15), with these
differences to the sketch below: no `elementTypes` parameter (the type is the number of entries before the -1 padding);
the elements in the order given; a mesh of one type keeps the strides of one element, the per-element offsets are for a
mesh of several types; `CreateSolidFEM` creates one object of any mix and no `ObjectSolidElement`;
`CreateSolidTetrahedraFromFEM` became `CreateSolidElementsFromFEM`; a history material is still for the tetrahedra
only (RG15.11.6). The user documentation is FEMsolids.md, section *A mesh of several element types*.


Written 2026-12-08 by decision 1 of solidElements.md: Hex8, Hex20, Wedge6, Wedge15 and Pyramid5 are built first as
the single element `ObjectSolidElement`; a mesh of these types is a set of single elements on the mesh nodes, slower
and without markers across the types. This section sketches the later `ObjectSolidFEM` that holds an imported mesh of
all seven types as one object, so that the superelement markers, the interfaces of a reduced body and the outputs see
the whole mesh.

**Interface.** Backward compatible: a mesh of one type keeps its rectangular `elementNodes`.

| parameter | today | with several types |
|---|---|---|
| `elementNodes` | `MatrixI`, 4 or 10 columns | `MatrixI` with as many columns as the largest element, the rows of the smaller elements padded with -1; a numpy array with `np.full(..., -1)`, so that the user and the `FEMmodel` keep one array |
| `elementTypes` (new) | - | `ArrayIndex`, the number of nodes per row (4, 5, 6, 8, 10, 15, 20); empty: every row has the type of the column count, as today. The number of nodes is the key of the type, as in the kernel |
| `numberOfIntegrationPoints` | one count for all elements | 0: the default of each type; a count other than 0 must be allowed for every type present (else an error); a count per type later only if asked |
| `initialStress` | one row per integration point, element by element | the same, the rows of an element starting at its point offset |
| `convectionFaces` | [element, face 0..3] | [element, face of its type]; the pressure is `LoadSurfacePressure` on a surface marker |
| `dataNodeNumbers` | one per element | the same; a material with history requires all elements to be tetrahedra (solidElements.md section 4) |
| `materialNumbers`, `elementMaterials` | the materials, the index of each element (built 2026-12-10, #4028) | the same, independent of the type |
| outputs at the integration points | one row per point | the same, by the point offsets |

**C++ data.** Per element its number of nodes, and the offsets into the arrays of today, which are already flat:
`pointStart[e]` (the weights, the rows of `initialStress` and of the history), `gradientStart[e]` (points x nodes x
3), `massStart[e]` (nodes^2), `stiffnessStart[e]` ((3 nodes)^2 with `constantStiffness`); `nodeElements` encodes
element * 20 + local node. The kernel is called with the number of nodes of the element, as `ObjectSolidElement` does;
the element vectors and matrices have the sizes of 20 nodes (solidElements.md section 2). The parallel tasks split the
elements by their cost (points x nodes^2) instead of their count. A mesh of one type takes the offsets of today
(constant strides), so that a tetrahedral mesh keeps its speed and its results to the bit.

**FEMmodel.** `GetSolidElements` returns the padded matrix with the types (an argument, so that its result for one
type stays), `CreateSolidFEM` adds one object for all blocks instead of the `ObjectSolidElement` per element of
decision 1, `ComputeMassAndStiffnessMatrices` and `ComputePostProcessingModes` follow; `MeshNodalOutputs` takes
the types.

**Open, for the build.** Whether `ObjectSolidElement` objects already in a model are replaced by `CreateSolidFEM`
only (a model built by hand keeps them); the order of the elements (as given, or sorted by type internally for the
loops); the timing of the offsets against the strides on a large Tet10 mesh.

---

## 4. Background: the reduced FFRF body and where the nonlinearity enters

This section is the basis of tiers 3 and 4.

### 4.1 Kinematics and equations

**Setup:**
- The body frame has origin $\mathbf{r}$ and rotation $\mathbf{A}$.
- The mesh nodes in the body frame are at $\mathbf{x} = \mathbf{X} + \mathbf{u}_f$.
- The reduction is $\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q}$, with $\boldsymbol{\Psi}\in\mathbb{R}^{n_f\times m}$.

The kinetic energy is

$$
T = \tfrac12 \int_V \rho\, \dot{\mathbf{p}}^\mathrm{T}\dot{\mathbf{p}}\, dV, \qquad
\mathbf{p} = \mathbf{r} + \mathbf{A}\,(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q}).
$$

It gives the mass matrix and the quadratic velocity vector of `ObjectFFRFreducedOrder` exactly, for *any* constant
$\boldsymbol{\Psi}$ (Zwölfer and Gerstmayr 2021).

The strain energy $U = U(\mathbf{X} + \boldsymbol{\Psi}\mathbf{q})$ is invariant under the rigid motion, so the
elastic forces act only on the modal coordinates:

$$
\mathbf{Q}_\mathrm{el} = \begin{bmatrix} \mathbf{0} \\ \mathbf{0} \\ \mathbf{f}_r(\mathbf{q}) \end{bmatrix}, \qquad
\mathbf{f}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q}), \qquad
\mathbf{K}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\,\mathbf{K}_T(\boldsymbol{\Psi}\mathbf{q})\,\boldsymbol{\Psi}.
$$

Here $\mathbf{f}_\mathrm{int}$ and $\mathbf{K}_T$ are the internal force and the tangent of the total-Lagrangian
mesh. Today the object uses $\mathbf{f}_r = \mathbf{K}_r\mathbf{q}$ with a constant $\mathbf{K}_r$.

**Key decision: with a linear basis the inertia terms stay exact, and only the elastic force becomes nonlinear.**
- If the basis stays linear (but is *enriched* by nonlinear shapes), the mass matrix, the quadratic velocity vector,
  the markers and the analytic Jacobian are unchanged.
- The modelling error is then only in the span of $\boldsymbol{\Psi}$ and in the approximation of $\mathbf{f}_r$.
- The gyroscopic coupling, the spin softening and the Coriolis terms are already in the quadratic velocity vector.
- A quadratic manifold $\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q} + \tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$
  would change every inertia term (N6).

### 4.2 The St. Venant-Kirchhoff case: an exact cubic polynomial

With $\mathbf{S} = \mathbb{C}:\mathbf{E}$ and $\mathbf{H}$ linear in $\mathbf{q}$, the strain energy is quartic, and

$$
f_{r,i}(\mathbf{q}) = K^{(1)}_{ij}\,q_j + K^{(2)}_{ijk}\,q_j q_k + K^{(3)}_{ijkl}\,q_j q_k q_l .
$$

$\mathbf{K}^{(3)}$ is fully symmetric. The storage grows fast with $m$:

| $m$ | $\mathbf{K}^{(2)}$ entries | $\mathbf{K}^{(3)}$ entries, fully symmetric | $\mathbf{K}^{(3)}$ entries, symmetric in $j,k,l$ only |
|---|---|---|---|
| 10 | 550 | 715 | 2 200 |
| 30 | 13 950 | 40 920 | 148 800 |
| 50 | 63 750 | 292 825 | 1.1 M |
| 100 | 505 000 | 4.4 M | 17.2 M |

**Cost** (measured in 6.3):
- Online, a force evaluation costs $O(m^4)$: cheap for $m\le 20$, milliseconds at $m = 40$.
- The pre-computation is $m(m+3)/2$ directional derivatives of the tangent, projected (N5): minutes at $10^5$ TET10
  and $m = 20\ldots40$.
- For Neo-Hooke and Mooney-Rivlin the force is not polynomial, so a cubic fit would be an approximation of unknown
  range.

**Hence the recommendation: hyper-reduction (ECSW, N2/N3) for every material, the tensors as the exact reference of SVK
(N5).**

### 4.3 Frame, interfaces and what "small" means

- **Frame:**
  - With `excludeRigidBodyMotion=True` the frame is at interface 0. Nonlinear snapshots are then computed with
    interface 0 clamped, consistent with the frame.
  - The mean-axis frame (S5) is better without a natural reference interface, e.g. a free rotor disk. Every added
    shape is then mass-orthogonalized against $\boldsymbol{\Phi}_r$.
- **Rigid interface under finite rotation:**
  - A linear rotation mode moves interface nodes by $\boldsymbol{\theta}\times\mathbf{r}$ instead of
    $(\mathbf{R}(\boldsymbol{\theta})-\mathbf{I})\mathbf{r}$.
  - With Green-Lagrange strain this gives a spurious interface strain of $\tfrac12\theta^2$, e.g. 0.5 % at
    $\theta = 0.1$ rad.
  - A nonlinear model must contain the second-order rigid interface motion: the snapshots of N1 contain it.
- **Marker rotation:** `MarkerSuperElementRigid` has `rotationMode` BestFit, the polar decomposition of the weighted
  interface nodes, with precomputed modal matrices; Alternative is the default, and Standard is deprecated (#3768).
  Its range at large relative interface rotations of a nonlinearly deforming body is to be measured (N4).
- **Validity limit:** a linear basis, even enriched, cannot represent large rotations *inside* the body. Enriched
  bases reach moderate rotations, typically 15-30° between the interfaces of a slender part. Beyond that: several
  reduced bodies, `ObjectSolidFEM`, or beams.

---

## 5. Tier 3: rotordynamics, stress stiffening

Internal: the SolidFEM kernel (section 1.3). It extends the speed-dependent stiffness of Holzinger, Zwölfer, Trainotti
et al. (2025) to an arbitrary angular velocity, exact tangents and Exudyn's own mesh.

### 5.1 Physics and what the FFRF already contains

For a body rotating with angular velocity $\boldsymbol{\omega}$, the linearized elastic equations in the rotating frame
are

$$
\mathbf{M}\ddot{\mathbf{u}} + \left(\mathbf{D} + \mathbf{G}(\boldsymbol{\omega})\right)\dot{\mathbf{u}}
+ \left(\mathbf{K}_0 + \mathbf{K}_G(\boldsymbol{\sigma}_0) - \mathbf{K}_\mathrm{sp}(\boldsymbol{\omega}) + \mathbf{K}_\alpha(\dot{\boldsymbol{\omega}})\right)\mathbf{u}
= \mathbf{f}_\mathrm{cf}(\boldsymbol{\omega}) + \ldots
$$

- **Already in the reduced FFRF body**, from the kinetic energy:
  - the gyroscopic matrix $\mathbf{G}$;
  - the spin softening $\mathbf{K}_\mathrm{sp}$;
  - $\mathbf{K}_\alpha$;
  - the centrifugal load $\mathbf{f}_\mathrm{cf}$.
- **Missing:** the stress stiffening $\mathbf{K}_G(\boldsymbol{\sigma}_0)$ of the centrifugal prestress, which comes
  from the strain energy at second order.
  - Without it a rotating beam softens with $\Omega$ and becomes unstable (Kane, Ryan, Banerjee 1987).
  - Spin softening must **not** be added a second time. That is a common error with reduced matrices from a
    rotating-frame FE analysis.

### 5.2 The linear baseline and what follows from it (RG16.16.1, 2026-12-10)

`ffrfRotorCampbellTest.py` is the linear reduced rotor without stiffening: `CreateRotorMesh` of Hex20, HCB modes with
the two RBE3 bearing seats and `frame='none'` (the modes hold the rigid motions), the frame turning freely about the
axis and held otherwise, spring bearings.
- The reduced body follows the full mesh in the rotating frame to 1.1e-3 over the speed, the critical speed to 2e-5.
- Against a Timoshenko beam the backward conical whirl is 26 % low at 1500 rad/s. The beam has the centrifugal moment
  on a tilted section; the linear kinematics of the rotating frame lack it. A linear rigid tilt
  $\mathbf{u} = \boldsymbol{\theta}\times\mathbf{X}$ of a disk has no in-plane part, so the spin softening does not see
  it, and the moment comes back only through $\mathbf{K}_G(\boldsymbol{\sigma}_0)$ acting on the tilt:
  $\int\boldsymbol{\sigma}_0 : (\nabla\mathbf{u})^\mathrm{T}\nabla\mathbf{u}\,dV$ with the hoop and radial prestress.
  **So the stiffening is needed for every disk rotor, not only for thin blades**, and with `frame='none'` it acts on
  the rigid motions in the basis as well; this is physical, not a spurious term.
- The umbrella mode of the disk stays constant with the speed (1.5e-4), the baseline: with stiffening it rises by about
  3 % at 1500 rad/s (Southwell $S \approx 1$).
- With orthotropic bearings the equations of a frame spinning with the rotor are periodic in time; the test checks them
  at standstill only (question P17).
- The frequencies come out in the rotating frame; the mapping to the fixed frame by the circumferential harmonic is
  built (RG16.16.2, #4009).

**What it needs from the kernel.** The rotor mesh is Hex20, so tier 3 needs all element types, not only the
tetrahedra. `ComputeMassAndStiffnessMatrices` takes the linear matrices from a temporary system of `CreateSolidFEM`;
the tangent at a displacement $\mathbf{u}$ comes from the `MeshEvaluator` of R0, for all types, and
$\mathbf{K}_G(\boldsymbol{\sigma}(\mathbf{u}_k)) = \big(\mathbf{K}_T(\varepsilon\mathbf{u}_k) - \mathbf{K}_T(-\varepsilon\mathbf{u}_k)\big)/(2\varepsilon)$,
exact for SVK (its tangent is quadratic in $\mathbf{u}$) and $O(\varepsilon^2)$ for the other laws. R1, R3 and R6 take
their tangents from it (RG16.15.4, #4055); the temporary system of the first version gave the same to round-off, 6 to
10 times slower.

### R0. Mesh evaluator (built 2026-12-11, #4052)

Stateless functions on the element kernel, without a time integration:

```python
ev = exudyn.FEM.nonlinear.MeshEvaluator(fem, material)     #one exudyn.cFEM.MeshEvaluator (C++) per element type
f  = ev.InternalForces(u)                                   #3n
K  = ev.TangentStiffness(u)                                 #sparse CSR
dK = ev.TangentDirectionalDerivative(u, v)                  #d/de K_T(u + e v) at e=0, sparse
KG = ev.GeometricStiffness(stress)                          #K_G of a given stress field (per integration point)
G  = ev.ProjectedElementForces(Psi, Q)                      #per element e, snapshot s: Psi_e^T f_e(Psi_e q_s)  (N2)
U  = ev.StrainEnergy(u)
```

- The kernel (`ElementForces`, `ReferenceData`, `StrainEnergy`) is already stateless and parallel per element task.
- The directional derivative is exact by central differences of the element tangent for SVK, and $O(\varepsilon^2)$
  otherwise.
- $\mathbf{K}_{G,e} = \int (\nabla_X\mathbf{N})^\mathrm{T}\mathbf{S}\,\nabla_X\mathbf{N}\,dV\otimes\mathbf{I}_3$ is
  already inside the analytic tangent; it only needs to be callable with an external $\mathbf{S}$ (initial stress uses
  the same).
- **Element types:** those of `ObjectSolidFEM` and `ObjectSolidElement`, as `ComputeMassAndStiffnessMatrices`.
- **Built:** in C++ for all types, the elements colored for the parallel assembly; the tangent 15 to 20 times faster
  than through a system. Tested against finite differences and the system Jacobian (femMeshEvaluatorTest.py,
  test_femTangentStiffness.py). The tangents of tier 3 come from it (section 5.2); an element in several element sets
  has the material of the last set, as in `ComputeMassAndStiffnessMatrices` (#4056).

### R1. The tangent at a prestressed state

`fem.ComputeMassAndStiffnessMatrices(material, ..., prestressState=None)`. `prestressState` is a displacement vector
or the result of a static solve. The linearization happens at that state instead of with `linearKinematics=True`.

Built 2026-12-11 (#4036): the tangent of `MeshEvaluator` at the state, the mass matrix of the reference,
`meanDilatation` for Mooney-Rivlin (#4056); tested against the system Jacobian and with the frequencies of a
prestressed plate (femPrestressedStiffnessTest.py).

### R2. Euler and Coriolis loads of a moving frame in `ObjectSolidFEM`

Built 2026-12-10 (#4033) as `DistributedLoadType.FrameMotion` of `LoadDistributed`, with the 12 parameters
$[\mathbf{x}_A, \boldsymbol{\omega}, \dot{\boldsymbol{\omega}}, \mathbf{a}_A]$ in the frame, which is the global
frame of the model; a time-varying frame sets them in a `preStepUserFunction`. Test: solidFEMFrameMotionTest.py.
- **Body force:** $-\rho(\mathbf{a}+\dot{\tilde{\boldsymbol{\omega}}}\mathbf{x}+\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{x})$,
  plus the Coriolis force $-2\rho\tilde{\boldsymbol{\omega}}\dot{\mathbf{x}}$.
- **Jacobians:** nodal mass $\otimes(\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}+\dot{\tilde{\boldsymbol{\omega}}})$
  and $\otimes\,2\tilde{\boldsymbol{\omega}}$.
- **Uses:**
  - the centrifugal static solutions of R6;
  - a full-order rotating reference model, whose Campbell diagram comes from
    `ComputeODE2Eigenvalues(computeComplexEigenvalues=True)`.
- **Test:** a rotating thin disk against the analytic stress; the Southwell relation.

### R3. Geometric stiffening matrices

**Method.** For a prestress that is linear in load parameters $p_k$, the stiffness is linear in them:

$$
\bar{\mathbf{K}}(\mathbf{p}) = \bar{\mathbf{K}}_0 + \sum_k p_k\,\bar{\mathbf{K}}_{G,k}, \qquad
\bar{\mathbf{K}}_{G,k} = \boldsymbol{\Psi}^\mathrm{T}\mathbf{K}_G(\boldsymbol{\sigma}_k)\boldsymbol{\Psi}
= \boldsymbol{\Psi}^\mathrm{T}\Big(\frac{\partial\mathbf{K}_T}{\partial\mathbf{u}}\cdot\mathbf{u}_k\Big)\boldsymbol{\Psi}.
$$

Here $\mathbf{u}_k$ is the linear static response to unit load case $k$. Its support decides the prestress (P14):
- **Inertia relief** (S5, built): the load balanced by the rigid body inertia - the state of a free body. Right for a
  rotor on bearings: the centrifugal load of a balanced rotor spinning about a principal axis is self-equilibrated.
  The result does not depend on the origin of the frame: moving it adds a uniform field, which inertia relief balances
  completely, so `frameOrigin` of S5 does not change the matrices.
- **The reference interface clamped:** right for a blade or an arm held at its root, with the frame at that interface
  (`frame='firstInterface'`). Inertia relief would give a blade a tension that vanishes at both ends.

For a floating body the load cases are:

| load parameters | number | body force density |
|---|---|---|
| $\omega_1^2,\ \omega_2^2,\ \omega_3^2,\ \omega_1\omega_2,\ \omega_2\omega_3,\ \omega_1\omega_3$ | 6 | $-\rho\,\tilde{\boldsymbol{\omega}}\tilde{\boldsymbol{\omega}}\mathbf{x}$ |
| angular acceleration $\dot{\omega}_i$ | 3 | $-\rho\,\dot{\tilde{\boldsymbol{\omega}}}\mathbf{x}$ |
| translational acceleration of the frame incl. gravity $a_i$ | 3 | $-\rho\,\mathbf{a}$ |
| optional: interface wrenches of interface $j$ | 6 per interface | nodal loads by the interface weights |

These are the "geometric stiffening" terms of Wallrapp and Schwertassek (1991), stored in the Standard Input Data
(SID) and used by SIMPACK; Banerjee and Dickens (1990) give the equivalent "motion stiffness".

**Properties:**
- cheap: 12 matrices of size $m\times m$;
- exact to first order in the prestress;
- the energy is not exactly conserved for varying speed, which is accepted in practice.

The basis should contain the static shapes $\mathbf{u}_k$ of the dominant cases. Otherwise the centrifugal
deformation itself is missing; `ComputeInertiaReliefModes` (S5) gives them. R3 does not change the basis (P13): the
shapes are added before, by the basis functions, and R3 reports the part of each $\mathbf{u}_k$ outside the span of
the basis.

**Computation** (built 2026-12-10, #4029): the unit loads by `fem.GetInertiaLoadVectors(loadCases)` ($3n\times k$,
the mass matrix times the field); $\mathbf{u}_k$ by one factorization (`FEM/linearAlgebra.py`);
$\mathbf{K}_G(\boldsymbol{\sigma}_k)$ by the central difference of the tangent of the `MeshEvaluator` (section 5.2);
the projection by the basis.

```python
loads = fem.GetInertiaLoadVectors(['omegaSquared'])          #3n x 6, for ComputeInertiaReliefModes and R3
fem.ComputeInertiaReliefModes(loads, appendToBasis=True)      #the centrifugal shapes in the basis (S5)
fem.ComputeGeometricStiffeningMatrices(material=None, loadCases=['omegaSquared'], support=None)
# support: None from the frame of the basis (firstInterface: clamped there; none, meanAxis: inertia relief),
#          'inertiaRelief' or the index of an interface
# returns and stores fem.geometricStiffening = {'loadCases': ['omegaSquared'], 'matrices': 6 x m x m,
#                                               'support': ..., 'basisColumns': m, 'outsideBasis': ...}   (P12)
```

### R4. The stiffening in the reduced body

**Method:**
- The elastic force becomes $\bar{\mathbf{K}}(\mathbf{p})\mathbf{q}$, with $\mathbf{p}$ from the rigid body node:
  $\omega_i\omega_j$ exactly.
- Its Jacobian is taken with respect to $\mathbf{q}$ and the angular velocity.
- The accelerations $\dot{\boldsymbol{\omega}}$ and $\mathbf{a}$ couple into the mass matrix. They are either implicit
  (a Jacobian with respect to the accelerations) or lagged from the previous step. Decision P9: only
  $\boldsymbol{\omega}$ in the first version.
- **Prototype:** through `forceUserFunction` of `ObjectFFRFreducedOrder` (#4032); the tests compare the object with
  it.

**The C++ object** (P6: parameters of `ObjectFFRFreducedOrder`, no new object; P15 the layout):
- one parameter `geometricStiffnessMatrices`, a numpy matrix of $6m$ rows and $m$ columns: the six $m\times m$ blocks of
  $\omega_1^2, \omega_2^2, \omega_3^2, \omega_1\omega_2, \omega_2\omega_3, \omega_1\omega_3$ in this fixed order, with
  $\boldsymbol{\omega}$ the angular velocity of the rigid body node in the body frame; empty: no stiffening, the present
  object exactly. The accelerations of P9, if a test needs them, extend the same parameter to $12m$ rows (the row count
  tells); the speed polynomial of R6 has parameters of its own.
- the force $\big(\mathbf{K}_r + \sum_k p_k(\boldsymbol{\omega})\bar{\mathbf{K}}_{G,k}\big)\mathbf{q}$ in `ComputeODE2LHS`;
  the analytic Jacobian (#3212) gets $\sum_k p_k\bar{\mathbf{K}}_{G,k}$ in the block of $\mathbf{q}$ and
  $\partial p_k/\partial\boldsymbol{\omega}\,\mathbf{G}_\mathrm{local}$ in the block of the rotation velocities, for
  Euler parameters and Tait-Bryan angles as today; the other nodes and a user function take the numerical Jacobian.
- `computeFFRFterms=False` (a fixed base) ignores the parameter.
- Built 2026-12-11 (#4034), with the terms of $\dot{\mathbf{G}}\dot{\boldsymbol{\theta}}$ of Tait-Bryan angles in
  the quadratic velocity vector of `ObjectFFRFreducedOrder` (#4039) and `ObjectFFRF` (#4045).

```python
ObjectFFRFreducedOrder(..., geometricStiffnessMatrices=Kg)        #6m x m, P15
mbs.CreateFFRFReducedOrderObject(fem, ..., geometricStiffening=True)   #takes fem.geometricStiffening, checks m (P12)
```

**Tests:**
1. **Spin-up beam** (Kane, Ryan, Banerjee 1987): a cantilever on a hub spun up to $\Omega = 6$ rad/s in 15 s.
   Linear FFRF diverges; R4 is compared with `ObjectBeamGeometricallyExact`, ANCF and the full `ObjectSolidFEM`.
   Built 2026-12-11 (#4041): ffrfSpinUpSolidTest.py, the reduced body against `ObjectSolidFEM` of the same TET10
   mesh with `LoadDistributed` FrameMotion in the frame of the hub, 0.5 percent of the largest tip deflection; ANCF
   left out.
2. **Rotating blade:** eigenfrequency against $\Omega$ (Southwell, $\omega^2 = \omega_0^2 + S\,\Omega^2$), against
   the prestressed full mesh (R2).
3. **Rotor with disk on bearings:** `ffrfRotorCampbellTest.py` (5.2) with stiffening: the backward conical whirl
   moves to the beam with the centrifugal moment, the umbrella mode rises as Southwell, and the reduced body follows the
   full mesh with $\mathbf{K} + \mathbf{K}_G(\Omega^2) - \Omega^2\mathbf{M}_p$ in the rotating frame (matrices only,
   no R2 needed). Then the unbalance response and the three examples of Holzinger et al. (ffrfRotorWithDisks.py,
   ffrfBladedRotor.py, on the meshes of the paper, #4041, #4078).
4. **No double counting:** with $\bar{\mathbf{K}}_G = \mathbf{0}$ the present results are reproduced exactly.
5. **Basis independence:** the rotor with `frame='none'` (the tilt in the modes) and with the free-interface basis in
   the mean-axis frame (the tilt in the frame) give the same diagram.

Tests 2 to 5 are in ffrfGeometricStiffeningTest.py.

### R5. Reduced Campbell diagram

- **Method:**
  - projection on the reduced basis;
  - a dense first-order eigenproblem of size $2m$ per speed, with $\bar{\mathbf{K}}(\Omega)$ of R3;
  - mode tracking by MAC (`TrackModes` of `analysis.modal`).
- **Interface:** `fem.ComputeCampbellDiagram(..., reduced=True, geometricStiffening=True)`. An alternative is
  `ComputeODE2Eigenvalues` of the rotating reduced system at several speeds.
- **Test:** against the full-mesh diagram (L9) and the prestressed full mesh (R2).

Built 2026-12-11 (#4044): `reduced` and `geometricStiffening` of `ComputeCampbellDiagram`; M, K, the gyroscopic
matrix and the spin softening projected by the basis, the block of $\omega_\mathrm{axis}^2$ of
`fem.geometricStiffening` added to the speed-squared stiffness, the dense `_MatrixModes`; the harmonics and the tracking
on the modes of the mesh $\boldsymbol{\Psi}\boldsymbol{\zeta}$. The prestressed full mesh is the tangent of
`prestressState` (R1) at the linear inertia-relief state, not a static solve with R2: for steel the two differ by
$O(\Omega^4)$. `geometricStiffening` of the mesh itself is refused (no $\mathbf{K}_G$ of the full mesh is stored).
femReducedCampbellTest.py: a coarse free rotor, 16 free-free modes and the inertia-relief mode, against the full mesh
2e-4 without and against the prestressed full mesh 2.6e-3 with stiffening at 1500 rad/s (the nutation; the bending
modes 1e-4), in the turning frame against the linearized `ObjectFFRFreducedOrder` 4e-10.

### R6. Prestressed and parametric reduced models

Used for large prestress (soft or thin-walled disks, blades) or for mode shapes that change with speed.

**Method:**
1. Solve the nonlinear static centrifugal solution $\mathbf{u}_0(\Omega_s)$ for speeds $s = 1\ldots S$, using R2.
2. Take the tangents $\mathbf{K}_s = \mathbf{K}_T(\mathbf{u}_0(\Omega_s))$ *without* spin softening (R1, with
   $\boldsymbol{\omega} = 0$ after the static solve).
3. Compute the CB modes per speed, and a global basis by SVD together with $\mathbf{u}_0(\Omega_s)$.
4. Fit the reduced stiffness as a polynomial in $p = (\Omega/\Omega_\mathrm{ref})^2$,
   $\bar{\mathbf{K}}(p) = \bar{\mathbf{K}}_0 + p\,\bar{\mathbf{K}}_1 + \ldots + p^d\bar{\mathbf{K}}_d$, with
   $\Omega_\mathrm{ref}$ the largest speed. The higher terms measure the nonlinearity; a linear prestress has only
   $\bar{\mathbf{K}}_1$.

The reference stays the undeformed mesh, with $\mathbf{u}_0$ as a basis vector. R6 reduces to R3 for small prestress.

**Relation to Holzinger et al.**
- Their $\mathbf{K}_g = (\mathbf{K}_T(\omega_0)-\mathbf{K})/\omega_0^2$ is the secant version at one speed. R3 is the
  exact derivative.
- Both can be offered: the exact derivative as the default, the secant as R6 with one speed.

Built 2026-12-11 (#4053, #4054): `fem.ComputeParametricStiffeningMatrices(speeds, material=None, rotationAxis=2,
support=None, basisFunction=None, numberOfModes=None, ..., degree=3)`, stored in `fem.parametricStiffening` =
{'rotationAxis', 'speeds', 'degree', 'referenceSpeed', 'matrices' ($(d+1)\times m\times m$: $\bar{\mathbf{K}}_0
\ldots \bar{\mathbf{K}}_d$), 'offsets', 'support', 'basisColumns', 'staticStates', 'reducedStaticStates', 'fitError',
'offsetFitError', 'addedModes'}, cleared by a new basis and saved with the file (P12);
`ComputeCampbellDiagram(reduced=True, parametricStiffening=True)`.
- The static states by Newton's method in Python on the internal forces and the tangent of `MeshEvaluator`, the centrifugal
  load $\Omega^2\mathbf{M}\mathbf{P}(\mathbf{X}+\mathbf{u})$ at the deformed position (the field of R2, checked against
  the static solve with `FrameMotion` to 2e-15), continued in $\Omega^2$; the support as R3: the interface clamped or
  inertia relief by the six rows $\mathbf{R}^\mathrm{T}\mathbf{M}\mathbf{u} = 0$ with multipliers.
- $\bar{\mathbf{K}}_0$ is fixed to the reduced linear stiffness, so that one speed is the secant exactly; the fit of
  $(\bar{\mathbf{K}}_T(p_s)-\bar{\mathbf{K}}_0)/p_s = \bar{\mathbf{K}}_1 + \ldots + p_s^{d-1}\bar{\mathbf{K}}_d$ by
  least squares, the degree 3 by default (4 to 10 times closer than 2 on the blade of the test). The static offsets
  $\mathbf{f}_k$ are fitted the same way, so that the reduced elastic force $\bar{\mathbf{K}}(p)\mathbf{q} - \mathbf{f}(p)$
  is that of the mesh at its static state.
- The basis: `basisFunction(fem)` is called with the linear stiffness and the tangent of each speed; the global basis
  the leading SVD of all modes weighted by mass and $1/\omega$ (equal weights lost the low modes when the bases have
  many columns), the rigid motions kept exactly; then the static states outside the span, and for a basis with the
  rigid motions also their rotations $\mathbf{e}_k\times\mathbf{u}_0$: without them the rigid motions of the deformed
  mesh are not in the span and the free rotor gets spurious frequencies of 0.05 and 1.3 Hz. A fixed basis of the
  linear stiffness is not enough for a large prestress: on the soft blade of the test 16 HCB modes give 18 percent,
  the global basis 6e-4.
- The object, built 2026-12-11 (#4054): the parameters `parametricStiffnessMatrices` ($dm \times m$, $\bar{\mathbf{K}}_1
  \ldots \bar{\mathbf{K}}_d$; $\bar{\mathbf{K}}_0$ is `stiffnessMatrixReduced`), `parametricStiffnessOffsets` ($d \times m$),
  `parametricStiffnessReferenceSpeed` and `parametricStiffnessAxis` (unit vector in the body frame) of
  `ObjectFFRFreducedOrder`; the force $\sum_k p^k(\bar{\mathbf{K}}_k\mathbf{q} - \mathbf{f}_k)$ with
  $p = (\mathbf{a}^\mathrm{T}\boldsymbol{\omega}/\Omega_\mathrm{ref})^2$, the spin about the body axis (the tilt rates do
  not enter); the analytic Jacobian by $\mathbf{q}$ and, through $\partial p/\partial\boldsymbol{\omega}$, by the rotation
  parameters and their velocities in the same blocks as the geometric stiffening; `CreateFFRFReducedOrderObject(...,
  parametricStiffening=True)`, refused together with `geometricStiffening`. ffrfParametricStiffeningRotorTest.py: unbalanced
  disk and bladed rotors, tilted frame or tilted mesh against the rotor along z to 1e-11.

**Beyond R6:** with the nonlinear force of tier 4 and the centrifugal shapes in the basis, the stiffening (and its
nonlinearity in $\Omega$) appears without interpolation.

---

## 6. Tier 4: geometric nonlinearity of reduced bodies

Internal: the SolidFEM kernel through `MeshEvaluator` (R0, built in C++ for all element types). Revised 2026-12-12
(RG16.17.1) on the measurements of 6.2; the scripts are not in the repository, the numbers are reproduced by the tests of
RG16.17.2-4.

**Two questions, kept apart:** which subspace (the basis), and how the reduced force
$\mathbf{f}_r(\mathbf{q}) = \boldsymbol{\Psi}^\mathrm{T}\mathbf{f}_\mathrm{int}(\boldsymbol{\Psi}\mathbf{q})$ of 4.1 is
evaluated. The recommended way:
1. **A constant basis, enriched** (N1): the linear basis of the body (HCB, free-interface, inertia relief) with the
   modal derivatives of its dominant modes appended, and the nonlinear static snapshots where an interface turns
   relative to the frame; mass-orthonormal, the existing columns unchanged. The inertia terms, the markers and the
   frame of `ObjectFFRFreducedOrder` stay exact (4.1).
2. **The whole elastic force by ECSW** (N2, N3): $\mathbf{f}_r(\mathbf{q}) \approx \sum_{e\in\tilde{E}} \xi_e
   \boldsymbol{\Psi}_e^\mathrm{T}\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q})$, $\xi_e > 0$, the sampled elements and weights
   by NNLS on training snapshots, with the rows of the linear reduced stiffness in the training. Not the nonlinear
   remainder on top of the exact $\mathbf{K}_r\mathbf{q}$: that loses the stability of ECSW (6.2; this revises P8).
3. **The reduced SVK tensors as the exact reference** (N5) for small meshes: from $m(m+3)/2$ directional derivatives of
   the tangent, minutes at $10^5$ elements; they separate the hyper-reduction error from the basis error.
4. **One new item**, `ObjectReducedSolidForces` (N3) on the modal node, with the analytic tangent; the markers keep their
   types, interfaces that turn take BestFit (N4).

A reduced FFRF body with ECSW forces on its own solid elements, for every hyperelastic law of the kernel, would be a
distinctive feature: commercial codes use linear-in-load stiffening (SID), snapshot-based nonlinear flexible bodies, or
full nonlinear FE inside the multibody code.

### 6.1 Method families

| family | subspace | reduced force | pre-processing | run time | for Exudyn |
|---|---|---|---|---|---|
| polynomial tensors (SVK) | linear $\boldsymbol{\Psi}$ | $\mathbf{K}^{(1)}, \mathbf{K}^{(2)}, \mathbf{K}^{(3)}$ | $m(m+3)/2$ directional derivatives (6.3) | $O(m^4)$ | exact for SVK only: the reference (N5) |
| STEP, ICE, enforced displacement (Muravyov-Rizzi, Hollkamp-Gordon, Kuether-Allen-Mignolet) | linear (+ dual modes) | cubic fit | many full static solves | $O(m^4)$ | non-intrusive, for closed codes; no advantage with an own kernel |
| modal derivatives (Idelsohn-Cardona; Weeger et al.; Wu-Tiso for the FFRF) | $\boldsymbol{\Psi}$ + $\boldsymbol{\theta}_{ij}$ | any | one solve per pair | - | **N1**: `TangentDirectionalDerivative` and one factorization |
| POD of nonlinear snapshots | linear, problem-specific | any | full static or dynamic runs | - | N1 for interfaces that turn; `ObjectSolidFEM` gives dynamic snapshots |
| ECSW (Farhat et al. 2014, 2015) | - | sampled element forces, weights $\ge 0$ | NNLS on snapshots | $O(\lvert\tilde{E}\rvert)$ element evaluations | **N2, N3**: any material, symmetric tangent, energy conserving |
| DEIM, UDEIM (Chaturantabut-Sorensen; Tiso-Rixen) | - | interpolation of sampled force entries | POD of force snapshots, greedy indices | $O(\lvert\tilde{E}\rvert)$ | not chosen: unsymmetric tangent, no energy, less accurate (6.2) |
| quadratic manifold (Jain, Tiso, Rutzmoser, Rixen) | $\boldsymbol{\Psi}\mathbf{q}+\tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$ | ECSW or tensors | modal derivatives | small $m$ | not planned (N6) |
| spectral submanifolds, direct parametrisation (Haller, Jain; Touzé, Vizzaccaro, Opreni) | invariant manifold | polynomial | high-order parametrisation | very small | coupling to large rigid motion not established; offline validation only |

**ECSW against DEIM.** Both sample elements. DEIM interpolates the assembled force at a few coordinates through a
force POD and needs all elements around each sampled node; its projected tangent is not symmetric, the reduced force has
no potential, and it is unstable when the force POD misses a state. ECSW keeps the structure: the reduced force is the
gradient of $\sum_e \xi_e U_e(\boldsymbol{\Psi}_e\mathbf{q})$, so the tangent is symmetric, positive where the sampled
element tangents are, and time integration conserves energy as with the full model. The choice is ECSW.

### 6.2 Measurements (TET10 cantilever, SVK)

Cantilever $1\times0.1\times0.1$, clamped at $x=0$, `CreateBlockMesh` TET10 20 x 2 x 2 (480 elements, 3075
coordinates), tip load 100 (linear deflection 0.40, nonlinear 0.349 with 0.076 shortening); static, Newton on
`MeshEvaluator` as the full model. Training: 5 load cases (y, z, 45 degrees; 10 load steps each, 50 snapshots, the full
states projected on the basis); validation: y at 0.1 to 1 (on a training path) and two cases outside the training (30 degrees, y with an axial load).
Error: the tip displacement, maximum over the six validation cases.

| basis | $m$ | Galerkin (full force) | ECSW, tolerance 1e-2 / 1e-3 / 1e-4: elements and error |
|---|---|---|---|
| 6 clamped eigenmodes | 6 | 0.83 | - (the basis error) |
| + 10 modal derivatives of modes 1-4 | 16 | 5.5e-3 | 28: 1.4e-2 / 51: 9.7e-3 / 79: 5.4e-3 |
| + 5 snapshots | 11 | 2.1e-3 | - |
| + modal derivatives + snapshots | 21 | 3.1e-4 | 62: 2.2e-3 / 97: 6.6e-4 / 151: 2.6e-4 |

- **The basis.** The modal derivatives take the error from 83 % to 0.5 %, without any full nonlinear solve; snapshots
  of the load cases add one order.
- **The whole force, not the remainder.** ECSW of the nonlinear remainder on top of the exact $\mathbf{K}_r\mathbf{q}$
  (P8 as decided) needs fewer elements (22 at 1e-3) but fails on validation: errors of 0.2 to 3 and an indefinite
  reduced tangent. Training the whole force and adding the exact linear part back fails the same way. The remainder is a
  small difference of large element forces, and the positive weights no longer make the tangent positive.
- **The linear stiffness in the training.** With the $m^2$ rows of $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$
  added (the target $\mathbf{K}_r$), the linear eigenfrequencies of the sampled model converge with the tolerance (1.1e-3
  at 1e-4, against 2.1e-2 without) for 5 to 20 % more elements.
- **Lean training.** Snapshots from the reduced Galerkin solve (the full force projected, no full nonlinear solve) give
  the same: 99 elements and 5.6e-4 at 1e-3, against 97 and 6.6e-4.
- **Streamed training.** NNLS on the elements in 5 blocks, keeping only the active set, selects as many elements
  to the same residual (90 against 92 at 1e-3; with the linear rows 102 against 97).
- **DEIM** with as many interpolation coordinates as modes, or all of the force POD: 40 to 60 elements, errors 0.1 to 10,
  tangent asymmetry 1e-2.
- **SVK tensors** ($m = 16$, 152 directional derivatives, 2.6 s): the force equals the Galerkin force to 1e-9.

**Mesh independence.** The same on 40 x 4 x 4 (3840 elements, 19683 coordinates; whole force, without the linear rows):
93 elements at 1e-3 and 127 at 1e-4 (92 and 124 on 480 elements), error 2.8e-4 and 3.2e-4 against Galerkin 3.0e-4;
streamed 90. The sample depends on the basis and the tolerance, not on the mesh: 2.4 percent of this mesh, about 1e-3
of a mesh of 0^5$ elements.

### 6.3 Cost against mesh size and modes

Measured on TET10 block meshes (4.3-4.7 coordinates per element, 32 threads, `MeshEvaluator`): one internal force
0.025 s at $10^4$ and 0.074 s at $10^5$ elements; one tangent 0.04 s and 0.19 s; `ProjectedElementForces` 1-2 µs per
element and snapshot on one thread for $m = 10\ldots40$.

| | $10^4$ elements, $m$ = 10 / 20 / 40 | $10^5$ elements, $m$ = 10 / 20 / 40 |
|---|---|---|
| ECSW training matrix $\mathbf{G}$, all elements, $N_s = 100$ ($8 N_s m n_e$ bytes) | 81 / 161 / 323 MB | 0.8 / 1.6 / 3.2 GB |
| $\mathbf{G}$ of one block of $10^4$ elements, $N_s = 100$ | as above | 81 / 161 / 323 MB |
| computing $\mathbf{G}$, $N_s = 100$ | 0.08 / 0.12 / 0.16 s | 0.8 / 1.1 / 1.8 s |
| SVK tensors: $m(m+3)/2$ directional derivatives with projection | 65: 4 s / 230: 17 s / 860: 74 s | 27 s / 116 s / 620 s |
| $\mathbf{K}^{(3)}$ stored ($m^4$ doubles; fully symmetric: $\binom{m+3}{4}$) | 0.08 / 1.3 / 20 MB (6 kB / 71 kB / 1 MB) | the same |
| online force: tensors $\approx 2m^4$ flops | 20 k / 320 k / 5 M flops | the same |
| online force: ECSW, 100-300 sampled elements | 0.1-0.6 ms, independent of $m$ to first order | the same |

- **Memory, not time, limits the training**: $\mathbf{G}$ costs about a second at $10^5$ elements, but $N_s m n_e$
  doubles (2.4 GB for $N_s = 100$, $m = 30$). Hence `ProjectedElementForces(Psi, Q, elementNumbers=None)` takes a
  subset of elements, and `TrainECSW` streams the mesh in blocks (a memory limit, default 256 MB): NNLS on the active set
  and the next block, only the active columns kept, the target $\mathbf{b} = \boldsymbol{\Psi}^\mathrm{T}
  \mathbf{f}(\boldsymbol{\Psi}\mathbf{q}_s)$ always of the whole mesh (`InternalForces`). The elements are visited in a
  random order, so that the first blocks do not bias the sample to one end of the body.
- **The tensors** are feasible as the reference up to $m \approx 40$ and $10^5$ elements (minutes, MB); online they are
  cheaper than ECSW for $m \le 20$ (tens of µs), dearer at 40 (milliseconds). They are exact only for SVK; ECSW serves every hyperelastic law
  (P10) and grows with the sample, not with $m^4$. Whether the tensors also become an evaluation of the item for SVK is
  decided on the timings of RG16.17.4 (P21).

### N1. Enriched basis: modal derivatives and snapshots

**Modal derivatives** of the shapes $\boldsymbol{\psi}_i$, $\boldsymbol{\psi}_j$, with the supports of the basis (the
interfaces clamped, or inertia relief for a free body):

$$
\mathbf{K}_0\,\boldsymbol{\theta}_{ij} = -\,\frac{d}{d\varepsilon}\mathbf{K}_T(\varepsilon\boldsymbol{\psi}_j)\Big\vert_{\varepsilon=0}\boldsymbol{\psi}_i , \qquad \boldsymbol{\theta}_{ij}=\boldsymbol{\theta}_{ji}.
$$

- **Cost:** one `TangentDirectionalDerivative(0, psi_j)` per $j$ (exact for SVK) and one back-substitution per pair with
  the factorization of `FEM/linearAlgebra.py`. Of the $m(m+1)/2$ candidates a few are kept: those of the dominant modes
  (the lowest bending and torsion modes), weighted by $q_i^\mathrm{max}q_j^\mathrm{max}$ when amplitudes are known, then
  compressed by the mass-weighted SVD of `EnrichBasis`.
- **Not optional for solid meshes**: bending couples to the axial and thickness shapes; 6.2 gives 83 % without them.
- **Interfaces.** With the interfaces clamped the derivatives vanish at the interface nodes: the interface stays rigid
  and linear, $\boldsymbol{\theta}\times\mathbf{r}$, with the spurious strain $\tfrac12\theta^2$ of 4.3 at an interface
  that turns relative to the frame. The second-order rigid motion of the interface comes in by the **nonlinear
  snapshots**: interface 0 fixed, the nodes of interface $k$ moved by
  $\mathbf{t} + (\mathbf{R}(\boldsymbol{\theta})-\mathbf{I})(\mathbf{X}_i-\mathbf{X}_c)$ (RBE2; for RBE3 a joint on
  `MarkerSuperElementRigid` BestFit with a prescribed offset), ramped by the load steps, for the six directions with
  both signs and the pairs; the inertial unit loads (R3) and optionally POD of a full `ObjectSolidFEM` run as further
  load paths.
- **Before the SVD** the linear part is removed,
  $\mathbf{r} = \mathbf{u} - \boldsymbol{\Psi}(\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}\boldsymbol{\Psi})^{-1}\boldsymbol{\Psi}^\mathrm{T}\mathbf{M}\mathbf{u}$,
  each is scaled by $1/a^2$ of its amplitude, and the SVD is mass-weighted with a relative tolerance of
  $10^{-3}\ldots10^{-4}$.
- **Append only:** `EnrichBasis` appends mass-orthonormal columns and leaves the existing ones as they are, so the
  constraint-mode amplitudes of an HCB basis keep their meaning and `fem.interfaces` stays valid; it clears the
  stiffening data and `fem.hyperReduction` as every new basis does (P12).

```python
fem.ComputeModalDerivatives(material=None, modeIndices=None, tolerance=1e-3) -> Theta      #3n x k, not yet in the basis
fem.ComputeNonlinearSnapshots(material=None, interfaces=None, amplitudes=..., pairs=True, loadCases=None) -> U   #3n x Ns
fem.EnrichBasis(shapes, tolerance=1e-3, massWeighted=True)   #projection, scaling, SVD; appends to fem.modeBasis
```

### N2. ECSW training

$$
\mathbf{f}_r(\mathbf{q}) \approx \sum_{e\in\tilde{E}} \xi_e\,\boldsymbol{\Psi}_e^\mathrm{T}\,\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q}),
\qquad \xi_e > 0 .
$$

- **The training matrix:** the column of element $e$ holds $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{f}_e(\boldsymbol{\Psi}_e\mathbf{q}_s)$
  for the snapshots $s$ (`ProjectedElementForces`), each snapshot block scaled by the norm of its target, and the
  $m^2$ entries of $\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e(\mathbf{0})\boldsymbol{\Psi}_e$ (central differences of
  `ProjectedElementForces` at $\pm\varepsilon\mathbf{I}$), scaled entry by entry by the diagonal,
  $K_{ij}/\sqrt{K_{ii}K_{jj}}$, not as a block, so that the soft modes count as the stiff ones; the target is the sum
  over all elements.
- **The weights:** Lawson-Hanson NNLS stopped at $\lVert\mathbf{G}\boldsymbol{\xi}-\mathbf{b}\rVert \le
  \tau\lVert\mathbf{b}\rVert$, $\tau = 10^{-3}$ by default; streamed in blocks (6.3), the blocks swept up to three
  times, a further sweep taking up elements left out early while the residual is above the tolerance.
- **The snapshots** $\mathbf{q}_s$: the load steps of the nonlinear static solutions of N1 projected on the basis, or
  (lean, Rutzmoser-Rixen) those of the reduced model with the full force; for dynamics also states of a short reduced
  Galerkin run. The training uses the load paths of the application; the validation others (6.2, RG16.17.3).
- **Properties:** the tangent $\sum\xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$ is symmetric;
  Lagrangian, so energy conserving; any elastic material of the kernel. The linear stiffness is that of the samples, to
  the tolerance, not $\mathbf{K}_r$ exactly (P19).

```python
G = ev.ProjectedElementForces(Psi, Q, elementNumbers=None)      #(Ns m) x len(elementNumbers); None: all elements
ecsw = fem.TrainECSW(material=None, snapshotCoordinates=Q, tolerance=1e-3, linearStiffness=True, memoryLimit=2**28)
# returns and stores fem.hyperReduction = {'elementNumbers', 'weights', 'tolerance', 'error', 'basisColumns',
#                                          'material'}, saved with the file (P12)
```

### N3. The item of the hyper-reduced force

`ObjectReducedSolidForces` (P11), on the `NodeGenericODE2` of the reduced body; objects can share nodes, as
`ObjectSolidFEM` does.
- **Parameters:** the modal node; the sampled elements (the element types mixed in one object, rows padded with -1 as
  in `ObjectSolidFEM`, connectivity into its own list of reference positions); the rows $\boldsymbol{\Psi}_e$ of their
  nodes; the weights; the materials (a list, with the index of each element) as `ObjectSolidFEM`, without history and
  user laws; the integration rule. The item is a body on one node (`Body+SingleNoded`) with an empty mass matrix, so
  that the system assembles it as any body; its outputs are `Force` and `PotentialEnergy`. No `subtractLinearPart`: the item gives the whole elastic force, and the reduced body has
  `stiffnessMatrixReduced` zero (P19).
- **Force and Jacobian:** per sampled element the kernel's `ElementForces` at $\boldsymbol{\Psi}_e\mathbf{q}$, projected;
  the analytic Jacobian $\sum\xi_e\boldsymbol{\Psi}_e^\mathrm{T}\mathbf{K}_e\boldsymbol{\Psi}_e$ in the block of the modal
  coordinates only: the strain energy does not depend on the frame (4.1).
- **The floating frame:** unchanged. The basis is constant, so the mass matrix, the quadratic velocity vector and the
  inertia invariants of `ObjectFFRFreducedOrder` are exact for the enriched basis; they grow with $m$ only. The modal
  derivatives are stiff (membrane) coordinates: implicit integration with numerical damping, or the damping of the body,
  keeps them quiet.
- **Fixed base:** the same item on `ObjectFFRFreducedOrder` with `computeFFRFterms=False`.
- **With the stiffening:** exclusive with R4 and R6 (P18); with the centrifugal shapes and their modal derivatives in the
  basis the force contains the stiffening and its nonlinearity in $\Omega$.
- **Stress output:** the `outputVariableModeBasis` stresses stay linear in $\mathbf{q}$; the nonlinear stress of a state
  is `MeshEvaluator.IntegrationPointStresses(Psi q)` in postprocessing.
- **Parallel:** the sampled elements are 100-300 of about 1 µs each for the force; the first version loops serially,
  the system parallelizes over objects. A loop over the element tasks of the kernel follows if the timing of RG16.17.4
  asks. **Measured 2026-12-12** (RG16.17.4, 20 x 2 x 2 TET10, 480 elements, one thread): the force of the item 0.084 ms
  for $m = 16$ and 53 sampled elements, 0.137 ms for $m = 23$ and 102; the Jacobian 1.35 ms and 2.88 ms (25-28 µs per
  element: $\mathbf{K}_e$ of TET10 and its projection); the SVK tensors in numpy 0.050 ms and 0.077 ms for the force.
  The force of the item matches the one-thread prototype of RG16.17.3; the tensors are faster still for these $m$, and
  the Jacobian of the item is the cost of a Newton step. P21 stays: the tensors remain the Python reference.
- **Newton:** the stiff coordinates of modal derivatives and snapshots leave the residual at a round-off above the
  default `newton.absoluteTolerance` $10^{-10}$; Newton then iterates and fails repeatedly (the spin-up beam: 27 s
  against 0.73 s with $10^{-6}$, the same result). The tests set $10^{-6}$; a tolerance relative to the stiffness of the
  coordinates would make the setting unnecessary.
- **Creating:** `mbs.CreateFFRFReducedOrderObject(fem, ..., hyperReduction=True)` takes `fem.hyperReduction`, checks
  `basisColumns`, adds the item with the stored material, sets the reduced stiffness to zero, and refuses
  `geometricStiffening` and `parametricStiffening`. The damping of the body is computed with the linear stiffness. The
  snapshots of `ComputeNonlinearSnapshots` need the support of the application: with `interfaces=[]` (inertia relief)
  the snapshots of a clamped beam carry rigid motion into the basis, in the spin-up beam a soft mode of 7 rad/s and
  twice the deflection; the warning `FEM.snapshotsMoveClampedInterface` (RG16.17.4.3) says so when the snapshots move
  the clamped interface of a basis of `frame='firstInterface'` by more than 1e-3 of their largest displacement.
- **Prototype** in RG16.17.3 through `forceUserFunction`, on the measured errors of 6.2, before the C++ item.

**The interface markers of a nonlinear reduced body.** `MarkerSuperElementPosition` and `MarkerSuperElementRigid`
stay as they are: they act on the rows of $\boldsymbol{\Psi}$ of their mesh nodes, which are constant; the added columns
add Jacobian columns, and the reaction forces of the joints act on the added coordinates by virtual work. What changes:
- Modal derivatives with clamped interfaces have zero interface rows: the markers see the linear interface motion only.
- Snapshot columns move the interface nodes by the second-order rigid motion, plus stretch. BestFit (the polar
  decomposition) ignores the stretch and gives the rotation exactly; Alternative (the rotation vector of the
  displacements) picks up a second-order error $\tfrac12\mathbf{W}^{-1}(\mathbf{J}\boldsymbol{\theta})\times\boldsymbol{\theta}$,
  $\mathbf{J} = \sum_i w_i\mathbf{p}_i\mathbf{p}_i^\mathrm{T}$, e.g. 0.02 rad for 0.2 rad of bending and torsion together
  on a round interface. **BestFit is the mode of the interfaces that turn relative to the frame** (proposed default of
  `hyperReduction=True`, P22); its precomputed `bestFitModes` grow to $9\times m$.
- An RBE2 interface is rigid only in the span of the basis; the markers average it as RBE3 does.

### N4. The range of BestFit

Measure on the link tests of RG16.17.4 how far BestFit reaches at large relative interface rotations of the nonlinear
reduced body, against `ObjectSolidFEM` with the same joints.

**Measured 2026-12-13** (RG16.17.5) on the link of `ffrfHyperReducedLinkTest.py` (TET10 10 x 1 x 1, E = 1e7; the
frame turned by 90 degrees, the second interface bent by $\theta$ and twisted by $\theta/2$ relative to the first; the
basis of the test, the snapshots of the second interface at 0.05 L and 1 rad in pairs, m = 67, 53 of 60 elements);
the largest error over the motion of the end position (of L) and of the joint torque (of its largest value):

| $\theta$ (rad) | BestFit | all elements, BestFit | Alternative |
|---|---|---|---|
| 0.25 | 0.50 % / 6.9 % | 0.49 % / 7.0 % | 0.65 % / 10 % |
| 0.5 | 0.44 % / 4.9 % | 0.43 % / 5.0 % | 1.8 % / 25 % |
| 1 | 0.66 % / 6.1 % | 0.73 % / 6.5 % | 14 % / 3.0 times |
| 1.5 | 1.2 % / 9.4 % | 1.3 % / 9.8 % | 48 % / 17 times |
| 2 | 1.2 % / 12 % | 1.2 % / 12 % | 64 % / 49 times |
| 2.5 | 0.6 % / 13 % | 0.6 % / 13 % | fails (120 %) |
| 3 | 2.2 % / 15 % | 2.3 % / 15 % | fails |
| 3.5 | 4.7 % / 23 % | 4.9 % / 23 % | fails |

- **BestFit does not break** up to 3.5 rad of bending with 1.75 rad of torsion (strains of 17 %): its errors are those
  of the basis - the force of all elements gives the same -, and grow smoothly beyond the 1 rad of the training.
  Alternative is usable to about 0.25 rad; at 0.5 rad its torque is 25 % off, beyond 2 rad it fails (the end is lost,
  in pure bending at 3 rad the solution diverges). This confirms P22.
- **The training amplitude**: snapshots at the amplitude of the application are not better: trained at 1.5 rad the
  link at 1.5 rad has 4.8 % and 36 % (m = 77), trained at 1 rad 1.2 % and 9.4 %; at 2 rad the snapshots of the
  interface turned in place with the other directions do not converge (`ComputeNonlinearSnapshots` stops). The
  interface paths turn the end in place, states far from those of a mechanism; 1 rad with pairs is a good default
  for a link, larger motions are reached by the basis itself.
- **Pairs**: without them (m = 39) the error at 1 rad is 9 % (3.7 % without the torsion): a bent end turns and
  moves, which single-direction paths do not combine.

### N5. Exact SVK tensors as a reference

$\mathbf{K}_T(\boldsymbol{\Psi}\mathbf{q}) = \mathbf{K}_0 + \mathbf{A}_1(\boldsymbol{\Psi}\mathbf{q}) +
\mathbf{A}_2(\boldsymbol{\Psi}\mathbf{q},\boldsymbol{\Psi}\mathbf{q})$ for SVK, with
$\mathbf{A}_1(\boldsymbol{\psi}_k)$ = `TangentDirectionalDerivative(0, psi_k)` and
$\mathbf{A}_2(\boldsymbol{\psi}_k,\boldsymbol{\psi}_l) = \tfrac12$(`TangentDirectionalDerivative(psi_k, psi_l)` $-\,\mathbf{A}_1(\boldsymbol{\psi}_l)$).
Projected, $B_{kij} = \boldsymbol{\psi}_i^\mathrm{T}\mathbf{A}_1(\boldsymbol{\psi}_k)\boldsymbol{\psi}_j$ and
$C_{klij} = \boldsymbol{\psi}_i^\mathrm{T}\mathbf{A}_2(\boldsymbol{\psi}_k,\boldsymbol{\psi}_l)\boldsymbol{\psi}_j$, and

$$
\mathbf{f}_r(\mathbf{q}) = \mathbf{K}_r\mathbf{q} + \tfrac12\,B_{kij}q_kq_j + \tfrac13\,C_{klij}q_kq_lq_j .
$$

$m(m+3)/2$ derivatives, no new C++ (6.3). `fem.ComputeReducedSVKTensors(material=None)` in Python, as the reference of
the tests (RG16.17.3): it separates the ECSW error from the basis error.

Measured 2026-12-13 against ECSW, on the TET10 beam of 60 elements (per evaluation, tensors in numpy, the item in C++):

| case | $m$ | sampled | tensors: build, size | ECSW force error | tensors: force / tangent | item: force / Jacobian |
|---|---|---|---|---|---|---|
| cantilever, HCB and derivatives | 7 | 23/60 | 0.05 s, 35 derivatives | 8.3e-4 | 0.007 / 0.005 ms | 0.018 / 0.28 ms |
| spin-up, enriched | 18 | 55/60 | 0.26 s, 189 derivatives, 0.8 MB | 1.3e-4 | 0.018 / 0.012 ms | 0.055 / 1.0 ms |
| link, enriched | 67 | 53/60 | 6.8 s, 2345 derivatives, 154 MB | 2.1e-2 | 4.5 / 3.8 ms | 0.20 / 7.8 ms |

The tensors reproduce the projected force of the mesh to 1e-10 relative (3e-8 for the spin-up, the round-off of the
stiff modes), the item reproduces the ECSW of the evaluator to 1e-15. The tensors grow with $m^4$: faster than the item
up to $m \approx 20$, twenty times slower at $m = 67$, the size of the basis that a link needs (RG16.17.4.1); the error
of ECSW is small against that of the basis there (all elements give the same as ECSW). **Recommendation for P21**: no
evaluation of the item by tensors; the tensors stay the Python reference. The online cost of the item is its Jacobian
(12 to 150 µs per sampled element), not its force: a cheaper tangent of the item is the measure that pays.

### N6. Quadratic manifold: not planned

$\mathbf{u}_f = \boldsymbol{\Psi}\mathbf{q} + \tfrac12\boldsymbol{\Theta}(\mathbf{q},\mathbf{q})$ saves the coordinates
of the modal derivatives, but $\partial\mathbf{u}_f/\partial\mathbf{q} = \boldsymbol{\Psi}+\boldsymbol{\Theta}\mathbf{q}$
makes every inertia term configuration dependent (invariants of size $m^3$ and $m^4$, convective terms), changes the
markers, and is a new object. With the modal derivatives in a linear basis the same accuracy costs a few more coordinates
and nothing of the FFRF (6.2). Reconsidered only if a test of RG16.17.4 needs fewer coordinates than N1 gives.

### Tests of tier 4

- **RG16.17.2, the basis** (no hyper-reduction): the cantilever of 6.2 with the full projected force, linear /
  modal derivatives / snapshots / both against the full mesh; $\boldsymbol{\theta}_{ij}$ symmetric and against the
  difference of static solutions; `EnrichBasis` mass-orthonormal with the existing columns unchanged.
- **RG16.17.3, training and prototype**: the cantilever, training on 5 load paths and validation on others (6.2), the
  tolerance sweep, streamed against one-block NNLS, the linear frequencies against $\mathbf{K}_r$, the SVK tensors (N5)
  against the Galerkin force (6.2: 1e-9) and against ECSW; the prototype through `forceUserFunction` in a free
  vibration released from the large static deflection against `ObjectSolidFEM`.
- **RG16.17.4, the item**: the same against the prototype to round-off; the analytic against the numerical Jacobian;
  the energy drift of undamped free vibration; the spin-up beam of `ffrfSpinUpSolidTest.py` with the centrifugal
  shapes and their modal derivatives in the basis against `ObjectSolidFEM` and against R4 (the same at small
  deflection, without the stiffening matrices); the two-interface link (the rod of a slider-crank, BestFit) against the
  full mesh with the same joints; Neo-Hooke against the full model; the CPU time against `ObjectSolidFEM`. The link
  built 2026-12-13 (RG16.17.4.1, `ffrfHyperReducedLinkTest.py`) as a chain of a driven hub, the link and a guide with
  a prescribed rotation, the link bent by 1 rad and twisted by 0.5 rad: 0.66 % of the length, 6 % of the joint torque.
- **RG16.17.5**: the range of BestFit on the link; the tensors against ECSW on the tests of RG16.17.4 (P21).

---

## 7. Work packages

Effort: S is under a day of agent work, M a few days, L a week or more. Each includes its test model and
documentation.

| WP | content | depends on | effort |
|---|---|---|---|
| **L0** | `FEMmodel`; `FEMinterface` its deprecated subclass in FEM/legacy.py; the conventions of 1.4; the 101 models and the manual migrated | - | M |
| **L1** | HCB on interface dicts, constraint rows, one factorization, `v0`, helpers | L0 | M |
| **L2** | vectorized node selection and weights, `GetNodesInBox` | - | S |
| **L3** | `MeshNodalOutputs` in C++, `ComputePostProcessingModes(backend=...)` | L5 (material per set) | S-M |
| L4 | one surface extraction, patches; C++ if the timing asks | - | S |
| **L5** | `surfaceSets`, set functions, the material per element set in `metaData`, the Position check | - | S |
| **L6** | `AddObjectFFRFreducedOrder` through `CreateFFRFReducedOrderObject` | - | S |
| **L7** | NGsolve as a backend; the `...NGsolve` functions as wrappers | L1, L3 | M |
| L8 | timing table; `SparseFactorization` if needed (RG5.9) | L1 | M |
| **L9** | the `FEMmodel` methods of the modal tools (`analysis.modal`), static check; Campbell test, sparse `GetGyroscopicMatrix` | modal tools of `analysis.modal` | S-M |
| L10 | merged into L0 | - | - |
| L11 | `KirchhoffMaterial` deprecation warning | material items cover the NGsolve regions | S |
| S1 | Abaqus parser completed | L5 | M |
| S2 | gmsh, Ansys `.cdb`, Matrix Market | L5 | S-M |
| S3 | NGsolve-free sister examples | S1 or S2 | S |
| S4 | `MergeCoincidentNodes`, `Merge`, `TieSurfaces` | L4, L5 | M |
| **S5** | `ComputeInertiaReliefModes`, `ComputeFreeInterfaceModes`, `CheckMeanAxisConditions`, `frameOrigin` | L1 | M |
| S6 | mesh tools | L5 | S each |
| S7 | `ObjectSolidFEM` of several element types (built 2026-12-12, RG15.11) | RG15.8 | M-L |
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

**Sequence:**
1. L0, L5, L2, L6, L1, L3, L9, L7; L4, L8 and L11 when measured or ready.
2. S5, S1/S2, S3, S4, S6.
3. R3, R4 (prototype, then C++) - the first visible result: the rotor of RG16.16.1 and the spin-up beam - then R5,
   R2, R1 and R6; R0 in C++ with tier 4. Tier 3 is done (RG16.15 and RG16.16 closed 2026-12-13).
4. N1, N2 with N5 as its reference and the Python prototype, N3, then N4.

**The sub-steps of tiers 1 and 2, in this order** (decided 2026-12-07; the plan steps RG15.3.3 and RG15.7.x). The
small steps that others build on come first; each is one commit with its test and documentation. `FEMmodel` came
before all others: every later step is written for it only. The decisions each needs are those of section 8; P1, P2
and P4 to P11 are decided.

| step | sub-step | WP | needs | effort |
|---|---|---|---|---|
| RG15.3.3 | The class `FEMmodel`; `FEMinterface` its deprecated subclass with the old signatures; the conventions of section 1.4; the models, examples and manual migrated | L0, L10 | - | M (done 2026-12-07, #3929) |
| RG15.7.1 | The data of the `FEMmodel`: `surfaceSets`, `GetNodeSet`/`GetElementSet` and set operations, the material per element set, the Position check | L5 | - | S (done 2026-12-07, #3930) |
| RG15.7.2 | Node selection and surface weights vectorized, `GetNodesInBox` | L2 | - | S (done 2026-12-07, #3932) |
| RG15.7.3 | `AddObjectFFRFreducedOrder` through the code of `CreateFFRFReducedOrderObject`, its signature kept | L6 | - | S (done 2026-12-07, #3933: found one code already) |
| RG15.7.4 | Hurty-Craig-Bampton on interface dicts: sparse constraint rows, one factorization in `FEM/linearAlgebra.py` (P4), a fixed start vector, the 400 lines split | L1 | P2 | M (built 2026-12-07, #3934, #3931; P2 #3938) |
| RG15.7.5 | Stress modes from the element kernel in C++, `ComputePostProcessingModes(backend=...)` | L3 | RG15.7.1 | S-M (built 2026-12-07, #3939) |
| RG15.7.6 | The modal tools of `exudyn.analysis.modal` and their `FEMmodel` methods, the static check, a tested Campbell diagram, the sparse `GetGyroscopicMatrix` | L9 | internals/analysisPackage.md decision 7 | S-M (built 2026-12-08, #3941; #3935 by RG15.7.15) |
| RG15.7.7 | NGsolve as a backend, the `...NGsolve` functions as wrappers | L7 | P1, RG15.7.4, RG15.7.5 | M |
| RG15.7.8 | the timings of L4 and L8, then L8 with RG5.9 | L4, L8 | P4, RG15.7.4 | S, M |
| RG15.7.9 | the `KirchhoffMaterial` warning, when the material items cover the regions of the NGsolve import | L11 | - | S |
| RG15.7.10 | The Abaqus parser completed, gmsh, Ansys `.cdb` and Matrix Market; one sub-step and one test per format | S1, S2 | RG15.7.1 | M |
| RG15.7.11 | NGsolve-free sister examples of the CMS tutorials | S3 | RG15.7.10 | S |
| RG15.7.12 | Merged meshes and surface ties | S4 | RG15.7.1 | M |
| RG15.7.13 | Mesh tools, one at a time | S6 | RG15.7.1 | S each |
| RG15.7.14 | Inertia relief, free-interface bases, the mean-axis frame | S5 | RG15.7.4 | M |

**The sub-steps of tiers 3 and 4** (the plan steps RG16.15-RG16.17, added 2026-12-10, in the sequence above; tier 4
as section 6 stands, revised first by RG16.17.1):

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
| RG16.17.2 | modal derivatives, snapshots, `EnrichBasis` | N1 | RG16.15.3 |
| RG16.17.3 | ECSW training of the whole force, streamed, the SVK tensors as its reference, and a Python prototype | N2, N5 | RG16.17.2 |
| RG16.17.4 | `ObjectReducedSolidForces` | N3 | RG16.17.3 |
| RG16.17.5 | the range of BestFit; the tensors against ECSW (P21) | N4, N5 | RG16.17.4 |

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
| P1 | NGsolve: `backend='ngsolve'` on the common functions of `FEMmodel`, or separate `...NGsolve` functions with aligned arguments in `FEMmodel` | **decided 2026-12-07**: backend (L7); the old functions as wrappers in `FEMinterface` only, removed with it |
| P2 | interface type per interface (`'type'` in the interface dict) to mix RBE2, RBE3 and FlexibleIE in one basis | **decided 2026-12-07**: yes, after L1; `computationMode` stays the default |
| P3 | the old HCB arguments (`boundaryNodesList`, `boundaryNodesWeights`, `verboseMode`, `timerTreshold`) | **decided 2026-12-07** by L0: only in `FEMinterface` |
| P4 | name and place of the factorization class (L8) | **decided 2026-12-07**: one place inside `exudyn.FEM` for the sparse factorization and the eigenvalue problems from L1 on (`FEM/linearAlgebra.py`, private functions: the factorization of a matrix or a saddle-point system, its solves with many right-hand sides, shift-invert `eigsh` with a fixed start vector, a dense path for small systems). L1, L7, L9 and S5 call it. `exudyn.solver.SparseFactorization` of L8 comes after the timing and plugs in there. |
| P5 | free-interface reduction: a function `ComputeFreeInterfaceModes` or a computation mode of the HCB function; inertia relief first | **decided 2026-12-07**: a function of its own, beside the HCB function; `ComputeInertiaReliefModes` first (smallest, most uses: gravity, centrifugal shapes for R3) |
| P6 | geometric stiffening: parameters of `ObjectFFRFreducedOrder` or a separate item | **decided 2026-12-07**: parameters of `ObjectFFRFreducedOrder` - it needs the angular velocity of the rigid body node, which the object has |
| P7 | the frame of nonlinear models | **decided 2026-12-07**: the interface-attached frame as default; the mean-axis frame of S5 for free rotors and disks |
| P8 | the linear part of the nonlinear force | **decided 2026-12-07**: exact in `stiffnessMatrixReduced`, only the remainder hyper-reduced; failed on the measurements of 6.2, replaced by P19 |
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
| P19 | the linear part of the hyper-reduced force (revises P8) | **decided 2026-12-12**: the whole elastic force by ECSW, the $m^2$ entries of the linear reduced stiffness in the training; `stiffnessMatrixReduced` zero on a body with the item. The remainder on top of the exact $\mathbf{K}_r$ gave errors of 0.2 to 3 and an indefinite tangent (6.2) |
| P20 | the training of a large mesh (the 2.4 GB of $\mathbf{G}$) | **decided 2026-12-12**: `ProjectedElementForces(..., elementNumbers)` and `TrainECSW` streamed in blocks under a memory limit, the elements in random order, the target of the whole mesh; no column-wise or matrix-free $\mathbf{G}$ |
| P21 | the SVK tensors | **decided 2026-12-12**: a Python reference (N5); an evaluation of the item for SVK only if RG16.17.4 measures it faster for the $m$ of the tests. Measured 2026-12-13 (N5): faster only to $m \approx 20$, twenty times slower and 154 MB at $m = 67$. **Decided 2026-12-13**: the tensors stay a Python function (`ComputeReducedSVKTensors`, about 50 lines), the exact reference of SVK and a second way for comparisons and special cases; no evaluation of the item by tensors |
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
