# The FEM module as a package

A design note of revision2026c group RG25 (proposed): `python/exudyn/FEM.py` becomes the package `exudyn.FEM`, the
places of everything added in 1.13.x are fixed before the 1.14 release, the module takes the material items, and
`ObjectSolidFEM` becomes a source of the mass and stiffness matrices, the modes and the interfaces of reduced bodies.
Most of the further work - C++ for the slow parts, importers, ties, modal tools - is planned for 1.14.x in a later
revision plan. Companions: [nonlinearFFRF.md](nonlinearFFRF.md) (nonlinear reduced bodies, rotors; 1.14.x),
[materials.md](materials.md) (the material items), [surfaceMarkers.md](surfaceMarkers.md) (RG24: the interfaces and
surfaces), internals/superElements.md (`MarkerSuperElementRigid`) and internals/solidTetrahedra.md.

The note started from an external draft (2026-11-24), checked against the code of 1.13.901 and revised with the
maintainer's decisions of 2026-11-25 (D1-D10, Section 17). "Homogenization" in the request meant the unification of the
implementation and its interface (Section 14), not computational homogenization of materials (D9).

## 0. Summary

1. **Package** (Section 2): `FEM/__init__.py`, `FEMcore.py` (the class `FEMinterface`, its data, storage, matrices),
   `mesh.py` (node selection, surfaces, weights, block meshes), `misc.py` (sparse and file helpers), `importers.py`
   (Abaqus, Ansys), `ngsolveInterface.py` (everything that imports `ngsolve`), `CMS.py` (eigenmodes,
   Hurty-Craig-Bampton, interfaces, postprocessing modes, the reduced-order FFRF interface, gyroscopic matrix and
   Campbell diagram), `FFRF.py` (the full `ObjectFFRF` and the Python user functions of the reduced-order FFRF, the
   research file), `nonlinear.py` (`ObjectSolidFEM`: `CreateSolidFEM` and its helpers). `import exudyn.FEM` needs SciPy
   and raises a clear ImportError without it (D12).
2. **`FEMinterface` stays one class with the same methods**, composed of private mixin classes of the topic files; every
   `fem.Method(...)` of 1.13.6 keeps working.
3. **`from exudyn.FEM import *`** gives the public names of 1.13.6 except the internal ones, which are dropped at once
   (D4, Section 3.9); `docs/manual/revisions.md` names the replacement of those a user could have used.
4. **Before 1.14** (Section 15): the cleanup of the old formats (NumPy 1.x, NPY, the old CSR format, the SciPy checks),
   the move, the placement of the 1.13.x additions, the user-function path of the reduced-order FFRF decoupled from its
   C++ path, the material arguments, and the mass and stiffness matrices from `ObjectSolidFEM` for the modes, with
   consistent interface weights of TET10 meshes.
5. **1.14.x** (Section 16): C++ for the postprocessing modes and the surface extraction, a reusable sparse
   factorization, the importers completed without new dependencies, ties, modal tools, the nonlinear reduced bodies of
   nonlinearFFRF.md.

## 1. Where we are

### 1.1 Content of `FEM.py` (5010 lines)

| block | lines | content |
|---|---|---|
| imports, `__all__`, flags | 1-60 | `useOldCSRformat`, `scipyInstalled`, 45 names in `__all__` |
| sparse helpers | 62-268 | SciPy checks, old CSR format conversions, NGsolve index resorting |
| file mode, Abaqus/Ansys readers | 269-766 | `FileNameToMode`, `ReadNodesFromAbaqusInp` (deprecated, 2029), `ConvertHexToTrigs`, `ConvertTetToTrigs`, Ansys MMF/txt readers |
| materials and Python element | 767-975 | `MaterialBaseClass`, `KirchhoffMaterial` (with NGsolve coefficient functions), `FiniteElement`, `Tet4` |
| full FFRF | 976-1199 | `ObjectFFRFinterface` (Python user functions) |
| reduced FFRF | 1200-1951 | `CMSObjectComputeNorm`, `ObjectFFRFreducedOrderInterface`, `HCBstaticModeSelection`, the postprocessing storage |
| `FEMinterface` | 1953-4866 | 59 methods: data and storage; Abaqus/Ansys/NGsolve imports; NGsolve eigenmodes, HCB, postprocessing; node selection; surfaces and weights; inertia, gyroscopic matrix; linear and NGsolve-nonlinear objects; curve samples; block mesh, solid elements and faces, `CreateSolidFEM`; scipy eigenmodes and HCB; postprocessing modes; Campbell diagram; consistency check |
| solid helpers | 4868-5010 | `_SolidPointsPerElement`, `SolidElementsSurface`, `CreateSolidTetrahedraFromFEM`, `InitialStressFromFunction` |

### 1.2 Added after the release 1.13.6

1.13.6 (tag `v1.13.6`, 2026-10-09) is the last public release. Added since, by comparison with the tag:
`FEMinterface.CurveSamples`, `CreateTetrahedralBlockMesh`, `GetSolidElements`, `GetSolidElementFaces`, `CreateSolidFEM`
and the module functions `SolidElementsSurface`, `CreateSolidTetrahedraFromFEM`, `InitialStressFromFunction`
(with the private `_SolidPointsPerElement`). Nothing was removed. Users of a release never saw these names, so they are
moved and changed before 1.14 without deprecation and without a note in `revisions.md` - the rule that held for the
names after 1.11.0 until 1.13.0, applied to what 1.13.6 did not contain.

### 1.3 Who uses it

Files of `python/` and `docs/manual/` (without the logs) using a name: `ImportMeshFromNGsolve` 34,
`ComputeHurtyCraigBamptonModes` 28, `CreateSolidFEM` 27, `CreateTetrahedralBlockMesh` 26, `KirchhoffMaterial` 18,
`ComputePostProcessingModes` (with the NGsolve variant) 16, `AddObjectFFRFreducedOrderWithUserFunctions` 9,
`CreateSolidTetrahedraFromFEM` 5, `CurveSamples` 4, `InitialStressFromFunction` 3,
`CreateNonlinearFEMObjectGenericODE2NGsolve` 1. In the library: `misc/mainSystemExtensions.py`
(`CreateFFRFReducedOrderObject` imports `FEMinterface`, `ObjectFFRFreducedOrderInterface`).

Not used outside `FEM.py`: the old CSR helpers, `CheckForSciPy*`, `WarnNumpy2`, `VectorDiadicUnitMatrix3D`,
`CyclicCompareReversed`, `FileNameToMode`, the NGsolve resorting functions, `PostProcessingModesToStorage/FromStorage`,
`MaterialBaseClass`, `FiniteElement`, `ConvertTetToTrigs`, `GetRigidBodyInertia`, `ComputeCampbellDiagram`,
`SolidElementsSurface`. `ConvertHexToTrigs` is used in `objectFFRFTest.py`, `Tet4` in `NGsolveTetrahedraImportTest.py`
and `runTestSuiteRefSol.py`.

### 1.4 Tooling that knows the file

- `setup.py:979`: `find_namespace_packages(..., include=('exudyn', 'exudyn.misc', 'exudyn.robotics',
  'exudyn.symbolics', 'exudyn.types'))` - `exudyn.FEM` must be added, or the wheel ships without the package.
- `tools/generators/utilityDocsModel.py`: `'FEM.py'` in the parsed files and the list of functions with checked
  mutable defaults; the methods of the mixins must appear under `FEMinterface` and keep their anchors `sec-fem-...`,
  which item descriptions cite (`ObjectFFRFreducedOrder`: `[](#sec-fem-feminterface---init--)`).
- `tools/checkAll.py` (`__all__` completeness), `tools/checkDeprecations.py`, `tools/checkUserScripts.py` (CSR rule),
  `python/testing/test_femSurfaceOrientation.py`.

## 2. Target structure

```
python/exudyn/FEM/
    __init__.py          the public names (__all__), from the topic files
    FEMcore.py           class FEMinterface (composed of the mixins), __init__ with all data members,
                         Get/SetDictionary, Save/LoadFromFile, Get/Scale matrices, node masses and supports,
                         NumberOf..., GetNodePositions..., GetRigidBodyInertia, CreateLinearFEMObjectGenericODE2
    mesh.py              _MeshMixin: node selection, surfaces, node weights, solid elements and faces, block mesh
    misc.py              sparse helpers, file-mode helper, SciPy checks (private where internal)
    importers.py         _ImportMixin and functions: Abaqus, Ansys
    ngsolveInterface.py  _NGsolveMixin, KirchhoffMaterial (D5): every use of ngsolve/netgen, imported in the functions
    CMS.py               _CMSMixin: eigenmodes, Hurty-Craig-Bampton (RBE2, RBE3, FlexibleIE, PolynomialIE), postprocessing modes,
                         mass and stiffness from ObjectSolidFEM, curve samples, gyroscopic matrix, Campbell diagram;
                         HCBstaticModeSelection, ObjectFFRFreducedOrderInterface, CMSObjectComputeNorm
    FFRF.py              ObjectFFRFinterface (the full ObjectFFRF)
    nonlinear.py         CreateSolidFEM, CreateSolidTetrahedraFromFEM, InitialStressFromFunction (not in __all__)
```

`exporters.py` only if the VTU export is ever done (D1, D10); no `rotordynamics.py` - the gyroscopic matrix and the
Campbell diagram stay in `CMS.py` until stress stiffening makes them grow (D8).

### 2.1 Dependency rules

- `FEMcore.py` imports the mixins and composes `FEMinterface`; the mixin files never import `FEMcore`. A module function
  that needs a `FEMinterface` takes it as an argument and uses its attributes (no import of the class).
- `misc.py` depends only on numpy, scipy and exudyn; all other files may use it.
- Only `ngsolveInterface.py` imports `ngsolve`/`netgen`, inside its functions, so `import exudyn.FEM` never needs
  NGsolve.
- `nonlinear.py` reads a `FEMinterface` and depends on `mesh.py`; `CMS.py` may call `nonlinear.py` (Section 6), never
  the other way round.
- C++ is reached through items and `exudyn.cUtilities`; no pybind code in the package.

### 2.2 One class over several files: mixins

| way | API | verdict |
|---|---|---|
| private mixin classes per topic, composed in `FEMcore.py` | unchanged | **chosen**; the docs generator collects the mixin methods under `FEMinterface` |
| wrapper methods in `FEMcore.py` calling module functions | unchanged | two places per function |
| module functions only (`CMS.ComputeHurtyCraigBamptonModes(fem, ...)`) | changed, 100+ call sites | no |

The mixins (`_CMSMixin`, ...) have no `__init__`; the data members are defined in `FEMinterface.__init__` only, the one
place that documents the data. `SaveToFile` writes dicts and arrays, not the class, so the stored files are not affected.

### 2.3 Names

`importers.py`, because `import` is a keyword (D1); `misc.py` (D2) - inside the package it is imported relatively
(`from .misc import ...`), so it does not clash with `exudyn.misc`; `ngsolveInterface.py` rather than `NGsolve.py`,
which on case-insensitive file systems is too close to `ngsolve`; `CMS.py` and `FFRF.py` as abbreviations the coding
style allows.

## 3. Where every name goes

**pub**: in `__all__`; **new**: added after 1.13.6, moves freely; **dep**: deprecated as today; **drop**: removed at the
move (D4); **priv**: renamed with a leading underscore in its file.

### 3.1 `FEMcore.py`

`FEMinterface` (pub) with `__init__`, `ConvertElementsLists2Numpy`, `ConvertSurfaceLists2Numpy`,
`NumpyArray2ListOfLists`, `GetDictionary`, `SetWithDictionary`, `SaveToFile`, `LoadFromFile`, `GetMassMatrix`,
`GetStiffnessMatrix`, `ScaleMassMatrix`, `ScaleStiffnessMatrix`, `AddElasticSupportAtNode`, `AddNodeMass`,
`NumberOfNodes`, `NumberOfCoordinates`, `GetNodePositionsAsArray`, `GetNodePositionsMean`, `GetRigidBodyInertia`,
`CreateLinearFEMObjectGenericODE2`. `CheckConsistency` is removed (maintainer 2026-11-25: used nowhere; it only
printed).

### 3.2 `mesh.py` (`_MeshMixin`)

| name | status | note |
|---|---|---|
| `GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInCube`, `GetNodesOnLine`, `GetNodesOnCylinder`, `GetNodesOnCircle` | pub (methods) | vectorized in 1.14.x |
| `GetNodeWeightsFromSurfaceAreas`, `GetSurfaceTriangles`, `GetSurfaceTriangles6`, `VolumeToSurfaceElements`, `GetBoundaryNodeSetsAsLists` | pub (methods) | the TET10 weights: Section 7.2 |
| `CreateTetrahedralBlockMesh`, `GetSolidElements`, `GetSolidElementFaces` | new (methods) | mesh tools, also for linear and CMS models without NGsolve |
| `SolidElementsSurface` | new, priv | the surface of `CreateSolidFEM`; merged with `VolumeToSurfaceElements` when the surface goes to C++ (1.14.x) |
| `ConvertHexToTrigs`, `ConvertTetToTrigs` | drop -> priv | used by the surface code; `objectFFRFTest.py` changed |

### 3.3 `misc.py`

| name | status | note |
|---|---|---|
| `SparseTripletsToScipySparseCSR`, `ScipySparseCSRtoCSR`, `CompressedRowSparseToDenseMatrix` | pub | |
| `CSRtoScipySparseCSR` | dep (1.11.0, 2029) | unchanged |
| `useOldCSRformat` | drop (Q1) | the old CSR format goes with its helpers (RG25.9) |
| `ConvertDenseToCompressedRowMatrix`, `AddEntryToCompressedRowSparseArray`, `CSRtoRowsAndColumns`, `MapSparseMatrixIndices` | drop | the old CSR format (Q1, RG25.9) |
| `scipyInstalled`, `WarnNumpy2`, `CheckForSciPyAndWarn`, `CheckForSciPyAndError`, `CheckForSciPyMatrix` | drop | NumPy 2 is the standard (D11), SciPy is required by the package (D12) (RG25.9) |
| `warnedCSRtoScipySparseCSR`, `warnedConvertDenseToCompressedRowMatrix`, `VectorDiadicUnitMatrix3D`, `CyclicCompareReversed`, `FileNameToMode` | drop -> priv | |

### 3.4 `importers.py` (`_ImportMixin` and functions)

| name | status |
|---|---|
| `ImportFromAbaqusInputFile`, `ReadMassMatrixFromAbaqus`, `ReadStiffnessMatrixFromAbaqus`, `ReadMassMatrixFromAnsys`, `ReadStiffnessMatrixFromAnsys`, `ReadNodalCoordinatesFromAnsys`, `ReadElementsFromAnsys` | pub (methods) |
| `ReadMatrixFromAnsysMMF`, `ReadMatrixDOFmappingVectorFromAnsysTxt`, `ReadNodalCoordinatesFromAnsysTxt`, `ReadElementsFromAnsysTxt` | pub (documented low-level readers) |
| `ReadNodesFromAbaqusInp` | dep (1.11.0, 2029) |

### 3.5 `ngsolveInterface.py` (`_NGsolveMixin` and functions)

| name | status | note |
|---|---|---|
| `ImportMeshFromNGsolve`, `ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve`, `ComputePostProcessingModesNGsolve`, `CreateNGsolveBoundaryNodeSets`, `GetNodesOfNGsolveBoundary` | pub (methods) | material arguments: Section 9 |
| `CreateNonlinearFEMObjectGenericODE2NGsolve` | pub (D6) | kept: NGsolve's functionality makes it the starting point of special implementations; `ObjectSolidFEM` is the C++ way |
| `KirchhoffMaterial` | pub (D5) | the name kept; deprecated in 1.14.x with expiry 2031, Section 9 |
| `MaterialBaseClass` | drop | the base class of `KirchhoffMaterial` only |
| `ResortIndicesOfCSRmatrix`, `ResortIndicesOfNGvector`, `ResortIndicesExudyn2NGvector` | drop -> priv | |

### 3.6 `CMS.py` (`_CMSMixin` and classes)

| name | status | note |
|---|---|---|
| `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes`, `ComputeHurtyCraigBamptonModes`, `GetEigenFrequenciesHz`, `ComputePostProcessingModes`, `GetGyroscopicMatrix`, `ComputeCampbellDiagram` | pub (methods) | |
| `ComputeMassAndStiffnessMatrices` | new (method) | from `ObjectSolidFEM`, Section 6 |
| `CurveSamples` | new (method) | the data of `MarkerSuperElementCurve`, next to the interface data of RG24 |
| `InternalComputePostprocessingMode` | priv | the worker of the Python postprocessing |
| `FiniteElement`, `Tet4` | drop -> priv (`_Tet4`) | used by `ComputePostProcessingModes` until it is C++ (1.14.x); `NGsolveTetrahedraImportTest.py` checks against the solid elements instead |
| `HCBstaticModeSelection`, `ObjectFFRFreducedOrderInterface`, `CMSObjectComputeNorm` | pub | |
| `ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrderWithUserFunctions`, `UFmassFFRFreducedOrder`, `UFforceFFRFreducedOrder` | pub (D6) | kept, no deprecation: the code of the user-function path moves to functions of `FFRF.py`; the class keeps the C++ path, and its method `AddObjectFFRFreducedOrderWithUserFunctions` calls the function of `FFRF.py` (Section 4.7) |
| `PostProcessingModesToStorage`, `PostProcessingModesFromStorage` | drop -> priv | |

### 3.7 `FFRF.py` and `nonlinear.py`

`ObjectFFRFinterface` (pub; the full FFRF, research only, maintainer 2026-11-02) in `FFRF.py`, with the user-function
path of the reduced-order FFRF (D6): `AddObjectFFRFreducedOrderWithUserFunctions(interface, exu, mbs, ...)` and the
user functions of the mass matrix and the forces, which read the data of an `ObjectFFRFreducedOrderInterface`. `nonlinear.py`, not in
`__all__` and imported as `exudyn.FEM.nonlinear`: `CreateSolidFEM` (Section 10), `CreateSolidTetrahedraFromFEM`,
`InitialStressFromFunction`, `_SolidPointsPerElement`.

### 3.8 The 1.13.6 names removed (D4), for `revisions.md`

They were in `__all__` of 1.13.6 and are not used outside `FEM.py` in the repository. `revisions.md` lists them in one
entry, with a replacement where a user could have used one:

| removed | instead |
|---|---|
| `ConvertDenseToCompressedRowMatrix`, `AddEntryToCompressedRowSparseArray`, `CSRtoRowsAndColumns`, `MapSparseMatrixIndices` | `scipy.sparse` (`csr_matrix`, `.tocoo()`), `SparseTripletsToScipySparseCSR` |
| `ConvertHexToTrigs`, `ConvertTetToTrigs` | `FEMinterface.VolumeToSurfaceElements`, `GetSurfaceTriangles` |
| `Tet4`, `FiniteElement`, `MaterialBaseClass` | `ComputePostProcessingModes`; the solid elements (`ObjectSolidTetrahedron`, `ObjectSolidFEM`) and the material items |
| `PostProcessingModesToStorage`, `PostProcessingModesFromStorage` | `FEMinterface.SaveToFile`, `LoadFromFile` |
| `ResortIndicesOfCSRmatrix`, `ResortIndicesOfNGvector`, `ResortIndicesExudyn2NGvector` | `ImportMeshFromNGsolve`, which sorts |
| `VectorDiadicUnitMatrix3D` | `np.kron(v, np.eye(3)).T` |
| `useOldCSRformat`, `ScipySparseCSRtoCSR`, `CSRtoScipySparseCSR` | SciPy CSR matrices, the format since 1.8.69 (Q1) |
| `scipyInstalled`, `WarnNumpy2`, `CheckForSciPyAndWarn`, `CheckForSciPyAndError`, `CheckForSciPyMatrix`, `warnedCSRtoScipySparseCSR`, `warnedConvertDenseToCompressedRowMatrix`, `CyclicCompareReversed`, `FileNameToMode` | none needed (internal) |
| `mode='NPY'` of `SaveToFile`, `LoadFromFile` and of `ObjectFFRFreducedOrderInterface.SaveToFile`, `LoadFromFile` | `mode='NPZ'` (the default); an old `.npy` file is read with NumPy 1.x and saved again as NPZ (D11) |

## 4. Existing functionality to improve or finish

### 4.1 A defect

`ComputeHurtyCraigBamptonModes`, `FEM.py:4050`: `if len(boundaryNodesList) != len(boundaryNodesList):` is always
False, and the check of each list's length is indented inside its `raise`, so neither runs; wrong weights are not
detected. A FIX issue with a test, before 1.14 (Section 15).

### 4.2 Interface weights of TET10 meshes

`GetNodeWeightsFromSurfaceAreas` distributes the area of each triangle of `surface[0]['Trigs']` by a third to its
corners. What `Trigs` holds for TET10 differs by source:

- `ImportMeshFromNGsolve(meshOrder=2)`: each 6-node face split into 4 flat triangles, so a mid node gets $A/4$ of each
  face and a corner $A/12$;
- `CreateTetrahedralBlockMesh(meshOrder=2)` and the Abaqus import (`VolumeToSurfaceElements`, `ConvertTetToTrigs`): the
  corner triangle only, so the **mid nodes of an interface get weight 0**.

Neither is the quadratic face. The consistent integral of the 6-node triangle's shape functions is 0 at the corners and
$A/3$ at the mid nodes, unusable for RBE3 averaging. Proposal: weights from `Trigs6` by the HRZ lumping of the consistent
face mass (its diagonal scaled to the area) - corners $A/19$, mid nodes $16A/57$ each (sum $A$) - and for TET4 the
present $A/3$; the same
weights for every source. Test: an interface of a TET10 block under a pure moment, RBE3 reproducing the rigid rotation;
the weights of the NGsolve and the block mesh equal. Before 1.14 (Section 15), since the interfaces of RG24 build on it.
Done (RG25.8, #3730): the HRZ weights from `Trigs6`; the moment test with Poisson's ratio 0 (pure bending exact in
Tet10) gives the end rotation of the beam to 0.2 percent, the corner triangles alone 5 percent.

### 4.3 Performance hot spots in Python (1.14.x)

| function | today | proposal |
|---|---|---|
| `ComputePostProcessingModes` | loop over elements and modes, `Tet4`, multiprocessing pool | C++ (5.1) |
| `VolumeToSurfaceElements`, `SolidElementsSurface` | node-to-element lists, Python loops | one C++ face hashing (5.2) |
| `GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInCube`, `GetNodesOnCylinder`, `GetNodesOnCircle` | loop over all nodes | one numpy expression each |
| `GetNodeWeightsFromSurfaceAreas` | loop over all triangles | vectorized, with 4.2 |
| RBE3 in `ComputeHurtyCraigBamptonModes` | dense SVD per interface (`FEM.py:4340`) | sparse constraint rows (4.5) |

### 4.4 The old formats: CSR, NumPy 1.x, NPY, the SciPy checks

Since 1.8.69 the matrices are SciPy CSR; `useOldCSRformat` and four helpers remained, read in six places, and in the
package the flag would silently stop working. They are dropped (Q1), before the move (RG25.9), so that the move does not
carry them. With them go `WarnNumpy2` and the NPY file mode, which needs NumPy 1.x (D11; NPZ is the default), and the
SciPy checks (`scipyInstalled`, `CheckForSciPy...`): the package imports SciPy at the top and raises an ImportError
naming SciPy if it is missing (D12).

### 4.5 Hurty-Craig-Bampton (1.14.x)

- **Sparse RBE3**: the averaging conditions as 6 sparse constraint rows per interface, $\mathbf{C}\mathbf{u}=\mathbf{r}$,
  static modes from the saddle-point system $\begin{bmatrix}\mathbf{K}&\mathbf{C}^\mathrm{T}\\\mathbf{C}&\mathbf{0}\end{bmatrix}$
  - no dense SVD, any interface size; the same machinery gives `FlexibleIE` (Section 7) with more rows per interface.
- **One factorization**: today `factorized` (static modes) and `eigsh` with a shift (eigenmodes) factorize
  $\mathbf{K}_{ii}$ separately; one factorization, passed to `eigsh` as `OPinv`, serves both (Section 8.2).
- **Repeatable results**: `eigsh` with a fixed start vector `v0`.
- **Code size**: 440 lines with three modes; split into helpers per mode (constraint matrix, static modes,
  fixed-interface modes, assembly of the basis).

### 4.6 Gyroscopic matrix and Campbell diagram (1.14.x)

`ComputeCampbellDiagram` builds dense first-order matrices (limit about 5000 unknowns) and is not tested. Proposal: a
reduced version (projection on a mode basis, dense eigenproblem of size $2m$), mode tracking by MAC between speeds, a
test against the analytic splitting of a disk rotor; `GetGyroscopicMatrix` checked for `np.dot` on sparse matrices.

### 4.7 Two ways to add a reduced body; the user-function path (D6)

The user-function path of `ObjectFFRFreducedOrderInterface` is kept (D6): the community uses it, and it is the simple
way to extend the reduced body. It is decoupled from the C++ path before 1.14 (RG25.10): `AddObjectFFRFreducedOrder`
creates the object with `computeFFRFterms=True` itself (today it calls the user-function method with no user
functions), and the user-function code - the method, `UFmassFFRFreducedOrder`, `UFforceFFRFreducedOrder` and the
precomputed matrices only they need - moves to functions of `FFRF.py`, the research file; the class keeps a one-line
method `AddObjectFFRFreducedOrderWithUserFunctions` calling it, so the 9 files that use it run unchanged.


`ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder(...)` and `mbs.CreateFFRFReducedOrderObject(...)` overlap with
different arguments. `CreateFFRFReducedOrderObject` is the recommended function; the interface class holds the data and
its `AddObjectFFRFreducedOrder` calls the same code with the same argument names (1.14.x).

### 4.8 The data of `FEMinterface` (1.14.x)

- `nodes` is a dict of node types, but every function requires exactly one `'Position'` set: documented as the only
  type, checked where the mesh is set.
- Sets: `nodeSets`, `elementSets`, and new `surfaceSets` - faces as `[element, face]` rows, the form of
  `GetSolidElementFaces` and of `pressureFaces` of `ObjectSolidFEM` - for pressures, ties and interfaces;
  `GetNodeSet(name)` and set operations.
- `metaData`: units (SI), the source file, the material per element set.
- One file for a reduced body: mesh, sets, modes, reduced matrices, stress modes.

### 4.9 Smaller items (1.14.x)

`CreateLinearFEMObjectGenericODE2` stays; its relation to `ObjectSolidFEM(linearKinematics=True)` documented.
`CMSObjectComputeNorm` extended to `ObjectSolidFEM`. Mutable default arguments (`color=[...]`,
`springStiffness=[...]`) become tuples or None at the move.

## 5. C++ functionality (1.14.x)

### 5.1 Postprocessing (stress and strain) modes

`ObjectSolidFEM` computes `StressLocal` and `StrainLocal` at the mesh nodes, each element evaluated at the node and
averaged over the elements of the node (internals/solidTetrahedra.md, section 4); with `linearKinematics=True` this is
the linear modal stress, also at the TET10 mid nodes. Missing is the batch for a matrix of displacement fields without
setting the system state $m$ times. Proposal: a stateless function on the element kernel,

```python
modes = exudyn.cUtilities.SolidMeshNodalOutputs(positions, elements, displacementFields, material,
                                                outputVariableType=exu.OutputVariableType.StressLocal)
# positions n x 3, elements e x 4 or e x 10 (C3D4/C3D10), displacementFields 3n x m; returns n x 6 x m
```

with `material` a material item or its dict; parallel over modes. It replaces the Python postprocessing, `_Tet4` and the
pool; checked against `ComputePostProcessingModesNGsolve` (TET4 exact, TET10 at the corners).

### 5.2 Surface extraction and node weights

```python
surface = exudyn.cUtilities.SolidMeshSurface(elements)   #faces of one element only, by hashing the sorted corners
weights = exudyn.cUtilities.SurfaceNodeWeights(positions, faces, nodeList)   #the weights of 4.2
```

One implementation for `VolumeToSurfaceElements` and `SolidElementsSurface`, outward by the element orientation (#3528),
linear in time; it also gives the `[element, face]` rows and connected surface patches (cylindrical bores as interface
candidates). It is the surface of the solid mesh for RG24.6 as well.

## 6. `ObjectSolidFEM` in the computation of modes

**What exists.** The chain works today in five lines, used by `markerSuperElementRigidBeamTest.py` and
`markerSuperElementCurveTest.py`:

```python
material = mbs.AddMaterial(MaterialSolidBasic(density=rho, youngsModulus=E, poissonsRatio=nu))
fem.CreateSolidFEM(mbs, material)
mbs.Assemble()
[M, K, D] = mbs.ComputeLinearizedSystem(useSparseMatrices=True)
fem.massMatrix, fem.stiffnessMatrix = M, K
fem.ComputeHurtyCraigBamptonModes(...)
```

`CreateSolidFEM` adds one `NodePoint` per mesh node in the order of `fem.nodes['Position']`, so the coordinates of the
system are the rows of the `FEMinterface` matrices. `ComputeLinearizedSystem(useSparseMatrices=True)` gives SciPy CSR
matrices without dense intermediates. `solidFEMTest.py` checks the tangent at the reference configuration against the
Abaqus stiffness of C3D4/C3D10 blocks to 1e-15 and the mass to 3e-15. The TET10 stiffness is exact with the 4-point rule
for straight edges, the mass with the mass rule.

**Done (RG25.7, #3729).** One method of `_CMSMixin`:

```python
fem.ComputeMassAndStiffnessMatrices(material, numberOfIntegrationPoints=0, lumpedMass=False)
# material: a material item (MaterialSolidBasic(...), ...), its dict, or {elementSetName: material} for several regions
# stores fem.massMatrix and fem.stiffnessMatrix (SciPy CSR), returns [M, K]
```

- inside: a temporary `SystemContainer`, `nonlinear.CreateSolidFEM` per element set on shared nodes with
  `linearKinematics=True`, `ComputeLinearizedSystem(useSparseMatrices=True)`; nothing else in the system (no constraints,
  no loads); `K = -dRHS/dq` as for the other bodies;
- the material as an item or dict, not an index (M11: no `mbs` is given); the same material object is then given to
  `CreateSolidFEM` for the full model or to the reduced body, so that the reduced and the full model are built from one
  material;
- after it, every function working on `fem.massMatrix`/`stiffnessMatrix` works without NGsolve:
  `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes`, `ComputeHurtyCraigBamptonModes` (RBE2, RBE3),
  `GetGyroscopicMatrix`, `GetRigidBodyInertia`, `ComputeCampbellDiagram`;
- the postprocessing modes: `ComputePostProcessingModes(material=...)` with a material item (Section 9) until 5.1;
- test: SolidFEM against NGsolve matrices on the same TET4 and TET10 mesh with straight edges (relative 1e-12), the
  eigenfrequencies, the HCB modes up to sign; the two test models above use the method.

Later (nonlinearFFRF.md, part A): a prestressed tangent (`prestressState`: the linearization at a static solution), the
mesh evaluator, the reusable factorization of Section 8.2.

## 7. Interfaces: RBE3, the polynomial interface and the surface markers

The interfaces of RG24 (surfaceMarkers.md, sections 4.1 and 4.2) are defined on the mesh. With `ObjectSolidFEM` as a
source of the matrices, one interface definition serves the reduced and the full body.

### 7.1 The interface data

An interface is computed once by the `FEMinterface` and given to the mode computation and to the markers:

```python
interface = fem.GetInterface(nodeList=None, faces=None, weighting='area', fields=None)
# nodeList: mesh nodes, e.g. fem.GetNodesOnCylinder(...); or faces: [element, face] rows (GetSolidElementFaces)
# returns a dict: 'nodes', 'weights' (Section 7.2), 'center', 'axes' (the principal axes of the weighted nodes),
#   'uv' (the coordinates of the nodes on the reference surface), 'fields' (3n x k, the polynomial fields of RG24),
#   'projector' (k x 3n, the weighted least-squares projector P of surfaceMarkers.md section 4.1)
```

- the nodes from a node selection or from surface faces - the faces give the weights of the quadratic face and, later,
  the patches of the surface marker (RG24.6);
- `fields=None` is RBE3 (no fields), a list of fields (`'stretch'`, `'shear'`, `'warping'`, `'bending'`, or a degree) the
  polynomial interface;
- the interface elements are `HCBstaticModeSelection.FlexibleIE` (RBE3-like) and `.PolynomialIE` (RBE2-like)
  (surfaceMarkers.md section 6); the name of the method is chosen in RG24.2.

### 7.2 The weights

The weights are those of Section 4.2 for every source; `MarkerSuperElementRigid` on the reduced body and on the solid
gets the same `weightingFactors` from `interface['weights']`, and `ComputeHurtyCraigBamptonModes` takes the same weights
for its RBE3 modes. Today the weights of the markers and of the modes are passed separately and may differ.

### 7.3 The static modes

`ComputeHurtyCraigBamptonModes(interfaces=[interface0, interface1, ...], computationMode=...)` accepts the interface dicts
besides `boundaryNodesList`/`boundaryNodesWeights`. RBE2 and RBE3 as today; `FlexibleIE` (RG24.2) adds per interface the
static modes of its fields by the weighted projection of RBE3, `PolynomialIE` those of the constrained fields - the
interface nodes follow the rigid motions plus the fields exactly, one static mode per field. With the matrices of Section 6, the modes come from the same element code as the full model.

### 7.4 The interface marker on the reduced and on the full body

`MarkerSuperElementInterface` (name open, RG24.3) gives the pose and the field amplitudes $\mathbf{a}$ of an interface:

- on `ObjectFFRFreducedOrder`: the pose of `MarkerSuperElementRigid` (rotationMode Alternative) and
  $\mathbf{a} = \mathbf{P}\boldsymbol{\Psi}_\Gamma\mathbf{q}$, with $\boldsymbol{\Psi}_\Gamma$ the rows of the modes at the
  interface nodes - constant, precomputed as `precomputeMarkerModes`;
- on `ObjectSolidFEM`: the pose of `MarkerSuperElementRigid` with rotationMode BestFit (no frame, internals/superElements.md
  section 5) and $\mathbf{a} = \mathbf{P}\,\big(\mathbf{R}^\mathrm{T}(\mathbf{x}_i - \bar{\mathbf{x}}) - \mathbf{p}_i\big)_i$, the
  nodal displacements relative to the best-fit rigid motion in the co-rotated frame, nonlinear through $\mathbf{R}$, with
  the Jacobian by the interface node coordinates only (as for the superelement markers, RG22.2.5).

The same `interface` dict - nodes, weights, projector - goes to both markers. `ObjectConnectorInterfaceSpringDamper` (RG24.3)
then ties a reduced body to a nonlinear solid: the nonlinear region of a part as `ObjectSolidFEM`, the rest as reduced
bodies, with equal poses and equal amplitudes at the cut. The test of RG24.3 (two beam-like bodies with an open
cross-section under torsion) gets a third variant: one reduced and one solid body, tied, against the one-body solid.

### 7.5 The surface for contact

The faces of the interface (or any surface set) are also the patches of the surface marker of RG24.6 (the element shape
of TET4/TET10 faces) and the control net of the Gregory patches of RG24.7; the face hashing of 5.2 provides them.

## 8. Independence from NGsolve, and dependencies

`import exudyn.FEM` needs NumPy and SciPy (D12): the mass and stiffness matrices are SciPy CSR matrices and every
workflow of the module uses them, so the package imports SciPy at the top and raises an ImportError naming SciPy and
`pip install scipy` without it. Exudyn itself imports `exudyn.FEM` only inside the functions that need it
(`mbs.CreateFFRFReducedOrderObject`), so the rest of Exudyn keeps NumPy as its only mandatory dependency.

### 8.1 The NGsolve-free chain

| task | with NGsolve | without NGsolve |
|---|---|---|
| geometry and mesh | `netgen.occ`, `ngs.Mesh` | `CreateTetrahedralBlockMesh` and further structured meshes; Abaqus and Ansys files |
| boundary node sets | NGsolve boundary names | geometric selection, Abaqus `*Nset`/`*Surface` (1.14.x), surface patches (5.2) |
| $\mathbf{M}$, $\mathbf{K}$ | `ImportMeshFromNGsolve` | Section 6 |
| eigenmodes, HCB | NGsolve variants (faster) | the SciPy path; Section 8.2 |
| postprocessing modes | `ComputePostProcessingModesNGsolve` | Python today, C++ (5.1) |

NGsolve stays the fast path for those who have it; tests run both paths on the same mesh where NGsolve is installed.
`NGsolveCMStutorial.py` and `CMSexampleCourse.py` get a sister example without NGsolve (1.14.x).

### 8.2 No new dependencies; the factorization (D7)

No package is added for the mesh importers (D7): the formats are read by parsers of the module (Section 11). `meshio`,
`gmsh` and `pypardiso` are not dependencies, not even optional extras.

**pypardiso** would serve one purpose: a faster sparse factorization of $\mathbf{K}_{ii}$ for the static modes and the
shift-invert eigen solve of large meshes ($10^5$-$10^6$ coordinates), where SciPy's SuperLU fills in. It brings the
`mkl` package (several hundred MB) as a dependency. Exudyn already loads MKL PARDISO at run time when the user has
installed MKL (`src/Linalg/PardisoMKL.cpp`, `exu.special.solver.PardisoInfo()`, internals/sparseSolvers.md section 3),
and has Eigen's SparseLU. **Recommendation:** no pypardiso; first a timing table (SuperLU, NGsolve, Exudyn's sparse
solvers on 50k, 200k, 500k coordinates); if the factorization dominates, a small factorization class of Exudyn's sparse
solvers exposed to Python (`Factorize(K)`, `Solve(B)` for many right-hand sides), used for the static modes and as `OPinv`
of `eigsh` - with RG5.9, in 1.14.x.

## 9. Materials in the FEM module

Today `KirchhoffMaterial(youngsModulus, poissonsRatio, density, planeStress, materials=None, fes=None)` has two roles:
a linear elastic material for the Python postprocessing (`Strain2Stress`, `StrainVector2StressVector`,
`LameParameters`), and with `materials` and `fes` a carrier of NGsolve coefficient functions for several regions.
`ImportMeshFromNGsolve` takes `density`, `youngsModulus`, `poissonsRatio` (or a dict per NGsolve material).

**Before 1.14** (the content of RG22.3.6, materials.md section 5): every function that takes a material accepts a
material item, its dict, or `{elementSetName: material}` for several regions, and a material index where it knows the
`mbs` (M11): `ImportMeshFromNGsolve(mesh, material=None, density=None, youngsModulus=None, poissonsRatio=None, ...)`,
`ComputePostProcessingModes(material=...)`, `ComputePostProcessingModesNGsolve(fes, material=...)`,
`ComputeMassAndStiffnessMatrices(material)`, `CreateNonlinearFEMObjectGenericODE2NGsolve(..., material=...)`,
`nonlinear.CreateSolidFEM(mbs, fem, material)`. The old arguments default to None; exactly one way is
given (M10). The NGsolve coefficient functions are built inside `ngsolveInterface.py` from the material items. Plane
stress (`planeStress=True`) concerns 2D only; no 2D postprocessing modes exist.

Done (RG25.6, #3731): the material arguments as new last parameters (`material=None`), so that the signatures of
1.13.6 stay valid; `KirchhoffMaterial` also takes items in `materials`.

**`KirchhoffMaterial`** lives in `ngsolveInterface.py`, the NGsolve workflow it belongs to, under its name (D5): it is
deprecated in 1.14.x with expiry 2031 once every function takes the material items; no rename.

## 10. `nonlinear.py` and `CreateSolidFEM` (D3)

```python
from exudyn.FEM.nonlinear import CreateSolidFEM
[oSolid, nodeNumbers] = CreateSolidFEM(mbs, fem, material, elementSet=None, nodeNumbers=None,
                                       color=(0.9, 0.4, 0.4, 1.), **parameters)
```

- `mbs` first, as in `CreateSolidTetrahedraFromFEM(mbs, ...)` and the `mbs.Create...` functions; `fem` the
  `FEMinterface` with the mesh;
- `material`: a material index of `mbs`, or a material item or its dict, which is added with `mbs.AddMaterial` (M11:
  the function knows the `mbs`); several element sets with their materials are several calls on the same `nodeNumbers`,
  as today;
- returns `[objectNumber, nodeNumbers]` as today: the `ObjectSolidFEM` and the mbs node numbers of all mesh nodes in the
  order of `fem.nodes['Position']`;
- `**parameters` are parameters of `ObjectSolidFEM` (`lumpedMass`, `numberOfIntegrationPoints`, `linearKinematics`,
  `pressureFaces`, ...); the history data nodes are created as today;
- the method `fem.CreateSolidFEM` is removed without deprecation (added after 1.13.6, Section 1.2); its 27 call sites
  change. `CreateSolidTetrahedraFromFEM` and `InitialStressFromFunction` move unchanged.

`nonlinear.py` is not in `__all__`: its interface can mature before it is promoted. It is also the home of part A of
nonlinearFFRF.md (the mesh evaluator, modal derivatives, ECSW training) in 1.14.x.

## 11. Imports and exports (D7, D10)

### 11.1 What works today

| source | works | missing |
|---|---|---|
| Abaqus `.inp` (`ImportFromAbaqusInputFile`) | nodes and **one** `*Element` block of C3D4, C3D10 (+H, MH, HS), C3D8(R), C3D20(R) of one part; surface triangles | several blocks and types; `*Nset`, `*Elset` (with `generate`), `*Surface`; several instances with `*Assembly` transformations; `*Include`; C3D6/C3D15; `*Material`/`*Elastic`/`*Density` as material items |
| Abaqus matrices | `*MATRIX OUTPUT, FORMAT=COORDINATE` | the DOF mapping with constrained nodes or rotational DOFs |
| Ansys (text exports, MMF) | nodes, elements, matrices with DOF mapping | `.cdb` archive; named selections as node sets |
| NGsolve | nodes, TET4/TET10, sets per material, boundary node sets, matrices | - |

### 11.2 Proposal (1.14.x)

Parsers of the module, no package added (D7): the Abaqus parser completed (blocks, sets, surfaces, assembly
transformations, `*Include`, materials as material items per element set); the Ansys `.cdb` blocks `NBLOCK`/`EBLOCK`
and the components; gmsh `.msh` version 4 ASCII (nodes, tetrahedra, physical groups as sets) and Matrix Market through
`scipy.io.mmread`. The consequence: each format is a parser of its own to maintain, and formats beyond these (Nastran
bulk, MED, binary formats) are left to the user's own conversion, e.g. to Abaqus `.inp`.

**VTU export** (D10): an option, not planned. It first needs the decision what is exported: only the `FEMinterface`
(mesh, sets, modes, stress modes), or simulation results of `ObjectFFRFreducedOrder`/`ObjectSolidFEM` from the solution
- a question of Exudyn's results, not of the FEM module.

## 12. Ties (1.14.x)

1. **Merge coincident nodes** (`fem.MergeCoincidentNodes(tolerance)`, merging two `FEMinterface` meshes): parts meshed
   separately with matching faces become one mesh.
2. **Surface tie of non-matching meshes** (as Abaqus `*TIE`): each node of the slave surface projected onto the master
   faces, $\mathbf{u}_s = \sum_k N_k(\xi_s,\eta_s)\,\mathbf{u}_{m,k}$; on the matrices before the reduction by
   $\mathbf{u} = \mathbf{T}\tilde{\mathbf{u}}$, $\tilde{\mathbf{K}} = \mathbf{T}^\mathrm{T}\mathbf{K}\mathbf{T}$, or on
   `ObjectSolidFEM` with existing items (`MarkerSuperElementPosition` with the weights $N_k$, a spherical joint or a
   spring-damper per node), a C++ connector only when measured necessary.
3. **Interface tie of reduced bodies and solids**: Section 7.4, RG24.3.

## 13. Further extensions (1.14.x)

| extension | content | file |
|---|---|---|
| modal tools | MAC, effective modal mass and participation factors, mass-orthogonality check, static check of a reduced model against the full matrices | CMS.py |
| modal damping | reduced damping from damping ratios per mode | CMS.py |
| fixed-base reduced superelements | CMS without floating frame for foundations and housings | CMS.py |
| interface reduction | for large or many interfaces | CMS.py |
| structured meshes | cylinder/tube, extrusion and revolution of a triangulation, TET4 to TET10, refinement | mesh.py |
| mesh checks | inverted and degenerate elements, unused and duplicate nodes, connected components, as a check function returning True/False with `verbose` | mesh.py |
| hexahedra, wedges | import and surface; elements when `ObjectSolidHexahedron` exists | mesh.py, nonlinear.py |
| thermal | thermal load cases of reduced bodies; temperature fields once the heat equation exists (RG22.3.8) | CMS.py, nonlinear.py |
| units | `fem.ScaleGeometry(factor)` for mm-t-s meshes | FEMcore.py |
| load distribution | nodal loads from a pressure on a surface set, modal loads | mesh.py, CMS.py |
| rotordynamics | the reduced Campbell diagram (4.6), stress stiffening (nonlinearFFRF.md, part B) | CMS.py |

## 14. Unification of the interface

New functions follow these conventions at once; old names get an alias with a deprecation only where the gain is clear
(1.14.x):

| topic | today | convention |
|---|---|---|
| capitalization | `ComputeEigenmodes`, `ComputeEigenModesWithBoundaryNodes`, `InternalComputePostprocessingMode` | "Eigenmodes", "PostProcessing" |
| geometric names | `GetNodesInCube(pMin, pMax)` takes a box | `GetNodesInBox`, the old name kept |
| materials | `youngsModulus, poissonsRatio, density`, `materials` dicts, `KirchhoffMaterial` | `material=` everywhere (Section 9) |
| reference frame | `positionRef`, `rotationMatrixRef`, `referencePosition` | `referencePosition`, `referenceRotationMatrix`, `initialVelocity`, `initialAngularVelocity` as the `mbs.Create...` functions |
| node lists | `boundaryNodesList` and `boundaryNodesWeights` in parallel | the interface dicts of Section 7.1 |
| results | stored in the object, returned by some functions | stored and returned |
| verbose | `verbose`, `verboseMode`, `timerTreshold` | `verbose` only |
| defaults | mutable lists | tuples or None |
| errors | differently formatted `ValueError`s | `"FEMinterface.Method: ..."` |

## 15. Before 1.14: the steps of RG25

| step | content | effort |
|---|---|---|
| RG25.1 | this design note and nonlinearFFRF.md: the external drafts checked and revised with D1-D10 | done |
| RG25.2 | a test of the public interface of `exudyn.FEM`: the names of `__all__` and the method signatures of 1.13.6 and today; the list of the FEM test models and examples | S |
| RG25.3 | the move: the package with the files of Section 2, the mixins, `__init__.py`, `setup.py` packages, the docs generator (mixin methods under `FEMinterface`, the anchors `sec-fem-...` kept), `checkAll.py`, `checkDeprecations.py`; no functional change, so the diff shows the moved code | M |
| RG25.4 | the places of the 1.13.x additions: `nonlinear.CreateSolidFEM(mbs, fem, material, ...)` (27 call sites), `CreateSolidTetrahedraFromFEM`, `InitialStressFromFunction` in `nonlinear.py`; `CreateTetrahedralBlockMesh`, `GetSolidElements`, `GetSolidElementFaces`, `_SolidElementsSurface` in `mesh.py`; `CurveSamples` in `CMS.py`; the internal names dropped or private (D4), the entry in `revisions.md`; mutable defaults | S |
| RG25.5 | the FIX of 4.1 with a test | S |
| RG25.6 | the material arguments (Section 9; RG22.3.6 done here or linked to it), `KirchhoffMaterial` in `ngsolveInterface.py` as D5 decides | M |
| RG25.7 | `ComputeMassAndStiffnessMatrices` from `ObjectSolidFEM` (Section 6), checked against NGsolve; the two marker test models use it | S |
| RG25.8 | the TET10 interface weights of Section 4.2, the same for every source | S |
| RG25.9 | the old formats (Section 4.4): `useOldCSRformat` and its helpers, `WarnNumpy2` and the NPY mode, the SciPy checks; SciPy imported at the top with a clear ImportError (D11, D12); before the move | S |
| RG25.10 | the user-function path of the reduced-order FFRF decoupled (Section 4.7, D6): `AddObjectFFRFreducedOrder` on its own, the user functions as functions of `FFRF.py` | S |

RG25.9 comes before the move (less to move). RG25.3 and RG25.4 are separate commits: the pure move first, then the
changes. The interface dicts of Section 7 come
with RG24.2/RG24.3, which build on RG25.7 and RG25.8.

## 16. 1.14.x, in a later revision plan

C++ postprocessing modes (5.1) and surface (5.2); vectorized node selection; sparse RBE3, one factorization,
repeatable `eigsh` (4.5); the factorization of Exudyn's solvers (8.2); the Abaqus, Ansys and gmsh parsers (11.2);
ties (12); the extensions of 13; the unification of 14; the reduced Campbell diagram (4.6); `CreateFFRFReducedOrderObject`
and the interface class (4.7); the data of 4.8; the NGsolve-free examples; nonlinearFFRF.md.

## 17. Decisions

| # | question | decision |
|---|---|---|
| D1 | `importers.py` or `fileIO.py` | `importers.py` (maintainer 2026-11-25); `exporters.py` only with a VTU export |
| D2 | `misc.py` or `sparseUtilities.py` | `misc.py` (maintainer 2026-11-25) |
| D3 | `CreateSolidFEM` as a function of `nonlinear.py` or a method | function of `nonlinear.py`, interface in Section 10 (maintainer 2026-11-25) |
| D4 | the internal names: forwarded with a deprecation, or dropped | mostly dropped at once; `revisions.md` names the replacements (Section 3.8) (maintainer 2026-11-25) |
| D5 | `KirchhoffMaterial`: M15 (rename with alias) or deprecation | the name kept, in `ngsolveInterface.py`, every function also takes material items, deprecated in 1.14.x with expiry 2031; replaces M15 (maintainer 2026-11-25) |
| D6 | deprecate the Python user-function path of `ObjectFFRFreducedOrderInterface` and `CreateNonlinearFEMObjectGenericODE2NGsolve` | neither: the user-function path is kept and decoupled into `FFRF.py` (Section 4.7); `CreateNonlinearFEMObjectGenericODE2NGsolve` stays as the starting point of NGsolve-based implementations (maintainer 2026-11-25) |
| D7 | optional dependencies | the importers kept in the design, no dependency added for them; pypardiso: Section 8.2 (maintainer 2026-11-25) |
| D8 | `rotordynamics.py` | no; Campbell and gyroscopic matrix in `CMS.py` (maintainer 2026-11-25) |
| D9 | computational homogenization | no; "homogenization" meant the unification of the implementation (maintainer 2026-11-25) |
| D10 | VTU export | kept as an option, not planned; first what can be exported (maintainer 2026-11-25) |
| Q1 | the old CSR format | dropped with `useOldCSRformat` and its helpers, before the move (maintainer 2026-11-25) |
| D11 | NumPy 1.x | NumPy 2 is the standard: `WarnNumpy2` and the NPY file mode removed (maintainer 2026-11-25) |
| D12 | SciPy | required by `exudyn.FEM`, imported at the top with a clear ImportError; the unused checks removed (maintainer 2026-11-25: rely on SciPy in the module; the import error proposed) |

## 18. Tests

- The interface test of RG25.2: every public name and method signature of `exudyn.FEM` of 1.13.6 present after the
  move, except the names of Section 3.8; the star import gives `__all__`.
- All FEM test models and examples give identical results after RG25.3 and RG25.4 (bitwise; no algorithm changes).
- `import exudyn.FEM` without NGsolve imports, and the functions needing NGsolve raise a clear message; without SciPy
  it raises an ImportError naming SciPy (D12).
- RG25.7: SolidFEM against NGsolve matrices, eigenfrequencies, HCB modes. RG25.8: the moment test of 4.2.
- The generated pages keep their anchors `sec-fem-...`.
