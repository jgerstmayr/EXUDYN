# The package exudyn.FEM inside

How `python/exudyn/FEM/` is organized: its modules, the class `FEMmodel` composed of mixins, the rules of the
dependencies, the material arguments, the matrices from `ObjectSolidFEM`, the weights of the interface nodes and the
two ways to add a reduced body. For whoever adds a function to the package; the user side is the manual,
{ref}`sec-theory-cms`, and the generated page of `exudyn.FEM`. The C++ items it feeds are in
[superElements.md](superElements.md) (ObjectFFRF, ObjectFFRFreducedOrder, the superelement markers) and
[solidElements.md](solidElements.md) (ObjectSolidFEM).

## 1. The modules

| file | contents |
|---|---|
| `__init__.py` | the check of SciPy, the star imports of the topic files, `__all__` as a literal (for the type checkers), `nonlinear` as a submodule |
| `FEMcore.py` | `FEMmodel(_MeshMixin, _MeshGeneratorMixin, _AbaqusImportMixin, _AnsysImportMixin, _GmshImportMixin, _MeshExportMixin, _ImportMixin, _NGsolveMixin, _CMSMixin, _StiffeningMixin, _ReducedNonlinearMixin)`: `__init__` with all data members, `GetDictionary`/`SetWithDictionary` (checks the one `Position` node list), `SaveToFile`/`LoadFromFile`, the named sets (`Add...Set`, `Get...Set`, `CombineSets`), the materials per element set in `metaData` (`SetMaterial`, `GetMaterial`), `GetMassMatrix`, `GetStiffnessMatrix`, the scaling, node masses and supports, `NumberOfNodes`, `GetNodePositions...`, `GetRigidBodyInertia`, `CreateLinearFEMObjectGenericODE2` |
| `mesh.py` | `_MeshMixin`: node selection (`GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInBox`, `GetNodesOnLine`, `GetNodesOnCylinder`, `GetNodesOnCircle`), node weights, surfaces (`GetSurfaceTriangles`, `GetSurfaceTriangles6`, `GetSurfaceFaceNodes`, `VolumeToSurfaceElements`, `GetSolidSurfaceFaces`, `GetSolidSurfacePatches`), `Transform`, `ScaleGeometry`, `MergeCoincidentNodes`, `Merge`, `TieSurfaces`, `GetSolidElements`, `GetSolidElementFaces`, `CheckMesh` (the Jacobians from `exudyn.cFEM.MeshJacobians`); `_SolidMeshSurface`, `_SolidElementsSurface`, `_ConvertHexToTrigs`, `_ConvertTetToTrigs`, `_ConvertWedgeToTrigs` |
| `meshGenerators.py` | the meshes made without a mesher, for tests and examples, placed by an `exu.HT`: the 2D quad meshes of profiles (`QuadMeshStrip`, `QuadMeshBetweenLines`, `QuadMeshAxisAlignedPolygon`), `_MeshGeneratorMixin` (`CreateExtrudedMesh`, straight or along a screw, `CreateBlockMesh`; the hexahedra split into tetrahedra, wedges and pyramids by the rule of the lowest node; `CreateCylinderMesh` and `CreateRotorMesh`: one 2D mesh of rings with a square core for the whole cross-section, each segment of the contour the extrusion of the rings within its radii) |
| `misc.py` | `SparseTripletsToScipySparseCSR`, `CompressedRowSparseToDenseMatrix`, the private sparse and file-mode helpers and those of the nodes shared by interfaces; numpy, SciPy and exudyn only |
| `importAbaqus.py` | `_AbaqusImportMixin`: `ImportFromAbaqusInputFile` (the keyword parser, parts, instances and assemblies, *Include, the sets, the materials of the sections), `ReadMassMatrixFromAbaqus`, `ReadStiffnessMatrixFromAbaqus` (*MATRIX OUTPUT as COORDINATE or MATRIX INPUT, mapped by `metaData['nodeLabels']`) |
| `importAnsys.py` | `_AnsysImportMixin`: `ImportFromAnsysArchive` (.cdb: `NBLOCK`, `EBLOCK` of the format SOLID with the degenerate bricks as wedges, pyramids and tetrahedra, `CMBLOCK` as node and element sets, the isotropic materials of `MP`/`MPDATA`), the readers of the text exports of Ansys (`ReadMassMatrixFromAnsys`, `ReadStiffnessMatrixFromAnsys`, `ReadNodalCoordinatesFromAnsys`, `ReadElementsFromAnsys` and the functions below them) |
| `importGmsh.py` | `_GmshImportMixin`: `ImportFromGmsh` (.msh version 4 ASCII: the solid elements with the mid nodes in the order of Abaqus, the physical groups as element, surface and node sets) |
| `meshExport.py` | `_MeshExportMixin`: `ExportToAbaqusInputFile` (the mesh, its sets and materials, the steps of the eigenfrequencies and of the matrices); the exports to other programs go here |
| `importers.py` | `_ImportMixin` (the matrices of Matrix Market files) and the deprecated `ReadNodesFromAbaqusInp`; a format whose reader grows large gets a file of its own, as Abaqus and Ansys |
| `ngsolveInterface.py` | `_NGsolveMixin` (`ImportMeshFromNGsolve`, which keeps the space `fes` for `backend='ngsolve'` and stores the materials; the postprocessing modes of `backend='ngsolve'`; the deprecated wrappers of the backend `ComputeEigenmodesNGsolve`, `ComputeHurtyCraigBamptonModesNGsolve`, `ComputePostProcessingModesNGsolve`, removed with `FEMinterface`; boundary node sets, `CreateNonlinearFEMObjectGenericODE2NGsolve`), `KirchhoffMaterial`, the conversion of the material arguments; imports `ngsolve`/`netgen` inside its functions |
| `CMS.py` | `_CMSMixin`: `ComputeEigenmodes`, `ComputeEigenmodesWithBoundaryNodes`, `ComputeHurtyCraigBamptonModes` (RBE2, RBE3, FlexibleIE, PolynomialIE, mixed per interface, the frame of `HCBframe`), `ComputeInertiaReliefModes`, `ComputeStaticResponseModes`, `ComputeFreeInterfaceModes`, `CheckMeanAxisConditions`, `GetInterface`, `ComputeMassAndStiffnessMatrices`, `ComputePostProcessingModes`, the modal tools on the mesh (`GetRigidBodyDirections`, `ComputeModalMasses`, `CheckMassOrthogonality`, `ComputeMAC`, `CheckStaticResponse`, `ComputeFreeFreeDampingRatios`), the eigenmodes with the ties of `TieSurfaces` as constraints, `CurveSamples`, `GetGyroscopicMatrix`, `GetCircumferentialHarmonics`, `ComputeCampbellDiagram` (on `exudyn.analysis.rotordynamics`); the classes and functions `ObjectFFRFreducedOrderInterface`, `HCBstaticModeSelection`, `HCBframe`, `CMSObjectComputeNorm`, `InterfaceQuadrature` |
| `stiffening.py` | `_StiffeningMixin`: the stiffening of a centrifugal prestress - `GetInertiaLoadVectors`, `ComputeGeometricStiffeningMatrices`, `ComputeParametricStiffeningMatrices` and the parameters of `ObjectFFRFreducedOrder` from their results ([reducedStiffening.md](reducedStiffening.md)) |
| `reducedNonlinear.py` | `_ReducedNonlinearMixin`: the enriched basis of the geometrically nonlinear reduced body - `ComputeModalDerivatives` (one factorization of $K_0$ with the interfaces of the basis clamped, or `_InertiaRelief`; the derivatives of the tangent by `_TangentDerivative` of stiffening.py), `ComputeNonlinearSnapshots` (Newton's method on the `MeshEvaluator` per load path, the prescribed increment of a moved interface carried into the free coordinates by the first tangent), `EnrichBasis` (projection, mass-weighted SVD, `_ModeSigns`); the hyper-reduced force - `TrainECSW` (the targets of the whole mesh by `InternalForces`, the training matrix of each block by `MeshEvaluator.ProjectedElementForces` of a subset of elements, `_NNLS` the Lawson-Hanson NNLS stopped at the tolerance and started from the weights of the former blocks), `ComputeReducedSVKTensors` (the derivatives of the tangent by `_TangentDerivative` and `TangentDirectionalDerivative`, projected); `_ReducedSolidForcesData` the parameters of `ObjectReducedSolidForces` of `fem.hyperReduction` (the sampled rows padded into their own nodes, the tetrahedra positively oriented, the rows of the basis, the materials used), taken by `ObjectFFRFreducedOrderInterface` for `AddObjectFFRFreducedOrder(hyperReduction=True)` |
| `FFRF.py` | `ObjectFFRFinterface` (the full ObjectFFRF), the user-function path of the reduced-order FFRF (section 5) |
| `linearAlgebra.py` | private: the linear algebra of the package in one place - `_Factorize` (SuperLU ordered by the minimum degree of $A^T + A$, or with `backend='ngsolve'` the sparse Cholesky factorization of NGsolve, or with `backend='pardiso'` PARDISO through `exudyn.solver.SparseFactorization`), `_SaddlePointSolve` (a stiffness with few, possibly dense constraint rows, by a Schur complement), `_SmallestEigenvalues` (shift-invert from a fixed start vector, also with constraints; dense `eigh`); the eigenmodes and the Hurty-Craig-Bampton modes of `CMS.py` call it with their `backend`, so that all backends run the same algorithm; further factorizations plug in here |
| `legacy.py` | `FEMinterface(FEMmodel)`, deprecated as a whole (D20, removed in 2031): the earlier names and arguments of the functions of `FEMmodel` (`boundaryNodesList`, `boundaryNodesWeights`, `nModes`, `verboseMode`, `timerTreshold`, `GetNodesInCube`, ...), each converted and passed to `FEMmodel`; no computation of its own |
| `nonlinear.py` | `CreateSolidFEM`, `CreateSolidElementsFromFEM`, `InitialStressFromFunction`: the solid elements on a mesh; not in the star import, imported as `exudyn.FEM.nonlinear`, so that its interface can mature before it is promoted |

**`FEMmodel` is one class over several files.** The mixins are private classes of the topic files with methods
only - no `__init__`; the data members are defined in `FEMmodel.__init__`, the one place that documents them.
`SaveToFile` writes dicts and arrays, not the class, so the layout of the classes does not reach the stored files.

**`FEMmodel` has one argument list per function, without aliases**: the interfaces of the Hurty-Craig-Bampton modes are
`interfaces` (node lists, or the dicts of `GetInterface` with their weights), the number of modes is `nEigenModes`,
the output switch `verbose`, internal functions are private, and an error names `FEMmodel.Function`. A changed name or
argument goes into `legacy.py` only, where `FEMinterface` converts it; the consumers (`mbs.CreateFFRFReducedOrderObject`,
`ObjectFFRFreducedOrderInterface`, ...) test `isinstance(fem, FEMmodel)` and take both classes.

**The rules of the dependencies.**

- `FEMcore.py` imports the mixins and composes the class; a mixin file imports `FEMcore` only inside a function
  (`CreateNonlinearFEMObjectGenericODE2NGsolve`); `legacy.py` imports `FEMcore`. A module function that
  needs a `FEMmodel` takes it as an argument.
- `misc.py` depends only on numpy, SciPy and exudyn; every other file may use it.
- Only `ngsolveInterface.py` and the backend `'ngsolve'` of `linearAlgebra.py` reach NGsolve, inside their functions, so
  `import exudyn.FEM` never needs it; `backend='ngsolve'` without NGsolve raises an ImportError naming the function.
- `nonlinear.py` reads a `FEMmodel` and uses `mesh.py`; `CMS.py` calls `nonlinear.py` inside a method, never the
  other way round.
- C++ is reached through items and `exudyn.cFEM`; no pybind code in the package.
- SciPy is required: the mass and stiffness matrices are None or SciPy CSR matrices, `__init__.py` raises an
  ImportError naming SciPy and `pip install scipy` without it. Exudyn imports `exudyn.FEM` only inside the functions
  that need it (`mbs.CreateFFRFReducedOrderObject`), so the rest keeps numpy as its only mandatory dependency.

**The tooling that knows the package.** `setup.py` lists `exudyn.FEM` among the packages; the documentation generator
parses `'FEM/'` into one page per module of `__init__.py` (`utilityDocsModel.PackagePages`): `FEM.md` with the header
of `__init__.py`, the list of the module pages and `FEMmodel` with the methods of `FEMcore.py`, and `FEM.mesh.md`,
`FEM.importAbaqus.md`, ... with the functions and classes of the module and the methods its mixin gives to `FEMmodel`;
all keep the labels of the package, so the anchors `sec-fem-...` that item descriptions cite stay;
`tools/checkAll.py` checks the `__all__` of each file; `python/testing/test_femPublicInterface.py` checks the names
and method signatures - those of `FEMinterface` - against the interface of the release 1.13.6 (`femInterface1136.json`): new parameters come last
with a default, the names removed on purpose are listed with their replacement in `docs/manual/revisions.md`.

## 2. The matrices from ObjectSolidFEM

`FEMmodel.ComputeMassAndStiffnessMatrices(material, numberOfIntegrationPoints=0, lumpedMass=False)` (#3729) builds a
temporary `SystemContainer`, stores the materials (`SetMaterial`) and adds one `nonlinear.CreateSolidFEM` of the
stored materials with `linearKinematics=True` - an element in several element sets has the material of the last, as in
`MeshEvaluator`, and an element of no set is refused -, and takes `ComputeLinearizedSystem(useSparseMatrices=True)`: SciPy CSR matrices without dense
intermediates, $\Km = -\partial \fv/\partial\qv$ as for the other bodies, nothing else in the system. `CreateSolidFEM`
adds one `NodePoint` per mesh node in the order of `nodes['Position']`, so the coordinates of the system are the rows
of the matrices. `material` is a material item, its dict or `{elementSet: material}`, not a material number (no `mbs`
is given); the same material is then given to `CreateSolidFEM` for the full model, so that the reduced and the full
model come from one material. With `prestressState` the stiffness matrix is the tangent of
`nonlinear.MeshEvaluator` at the given displacements (#4036, #4055), the mass matrix that of the system, total
Lagrangian; the tangents and their derivatives of `ComputeGeometricStiffeningMatrices` and
`ComputeParametricStiffeningMatrices` (stiffening.py) and the residual of its Newton's method come from the evaluator
as well; the evaluator takes elastic materials only. The derivative of the tangent of the geometric stiffening is the
central difference of two tangents with the step of 1e-3 of the mesh size, not `TangentDirectionalDerivative` with
1e-4, whose round-off is ten times larger in the reduced matrices.

After it every computation on `massMatrix`/`stiffnessMatrix` runs without NGsolve: the eigenmodes, Hurty-Craig-Bampton
(RBE2, RBE3, the interface elements), `GetGyroscopicMatrix`, `GetRigidBodyInertia`, `ComputeCampbellDiagram`. For
straight-edged elements the matrices equal those of NGsolve on the same mesh: the TET10 stiffness is exact with the
4-point rule, the mass with the mass rule (`solidFEMMassStiffnessTest.py`; `solidFEMTest.py` checks the tangent against
the Abaqus stiffness of C3D4/C3D10 to 1e-15).

## 3. The weights of the interface nodes

`GetNodeWeightsFromSurfaceAreas` gives each 3-node surface triangle's area $A$ by a third to its corners. A quadratic
mesh has its 6-node faces in `surface[0]['Trigs6']` for every source - the NGsolve import, `CreateBlockMesh`,
the Abaqus import through `VolumeToSurfaceElements` - and a 6-node face gives $A/19$ to each corner and $16A/57$ to each
mid node (#3730): the lumped (HRZ) mass of the face, its diagonal scaled to the area. The consistent integral of the
quadratic shape functions - 0 at the corners, $A/3$ at the mid nodes - would leave the corners without weight, and the
corner triangles alone the mid nodes. Measured: a TET10 beam under an end moment with RBE3 (Poisson's ratio 0, so that
pure bending is exact in TET10) gives the end rotation to 0.2 %, the corner triangles alone to 5 %
(`solidFEMInterfaceWeightsTest.py`). The same weights go to `MarkerSuperElementRigid` (`weightingFactors`), to the
RBE3 modes and to `GetInterface` (#3732), whose interfaces the interface elements FlexibleIE and PolynomialIE and
their markers take ([superElements.md](superElements.md)).

One extraction of the surface, `_SolidMeshSurface` in `mesh.py`, serves `VolumeToSurfaceElements`, the
`triangleMesh` of `CreateSolidFEM` (`_SolidElementsSurface`), `GetSolidSurfaceFaces` and `GetSolidSurfacePatches`:
`_SolidFaceCounts` counts the faces of all elements by their sorted corners with one sort (also the neighbours of
the Hex20 warning of `CreateSolidFEM`), and the faces of one element only are oriented outward whatever the
orientation of the elements, by the face table `_solidElementFaces` of `GetSolidElementFaces` (#3753, #3758, #3999).
For drawing, a quadrilateral becomes two triangles from its first corner, the top face of the hexahedra from corner 7
(`_quadSplitCorner`), the diagonal it always had; these triangles serve the node weights. The faces drawn are those
of `GetSurfaceFaceNodes`, the faces of the elements themselves in one matrix padded with -1, which
`EXUvis::AddMeshFace` (C++, also for `ObjectSolidElement`) draws as triangles with the bits `hiddenEdges` of the
diagonal set, an 8-node face as two 6-node triangles with the serendipity centre as the mid node of the diagonal (#4014). The patches join faces over shared edges whose normals differ by no
more than the feature angle, by labels propagated to the smallest face of each patch; numpy only, about 0.03 s for
the surface and the patches of a Tet10 mesh of 212k coordinates.

## 4. Materials

Every function that takes a material accepts a material item (`MaterialSolidBasic(...)`), its dict, or
`{elementSetName: material}` for several regions, and a material number where it knows the `mbs` (M11 of
[materials.md](materials.md)): `ImportMeshFromNGsolve(..., material=None)`, `ComputePostProcessingModes(material=...)`,
`ComputeMassAndStiffnessMatrices(material)`,
`CreateNonlinearFEMObjectGenericODE2NGsolve(..., material=None)`, `nonlinear.CreateSolidFEM(mbs, fem, material)`. The
`material` argument is the last parameter, so that the signatures of 1.13.6 stay valid; the old arguments (`density`,
`youngsModulus`, `poissonsRatio`, the dict `materials`) default to None, exactly one way is given (#3731).

Inside, `ngsolveInterface._KirchhoffMaterialOf` turns any of these into a `_KirchhoffMaterial`: the data carrier of the
stress modes of NGsolve - one linear elastic material, or with `materials=` and `fes=` the NGsolve coefficient functions
of several regions, which also takes material items -, with `Strain2Stress`, `StrainVector2StressVector`,
`LameParameters`. The public `KirchhoffMaterial` is its deprecated subclass (removed in 2031, #3995): every use is
covered by a material item, by `{name: material}` for the regions of an NGsolve mesh, or by the materials that
`ImportMeshFromNGsolve` stores per region (`material=None`).

## 5. Two ways to add a reduced body

`ObjectFFRFreducedOrderInterface.AddObjectFFRFreducedOrder` creates `ObjectFFRFreducedOrder` with `computeFFRFterms=True`,
the C++ path. The user-function path - the mass matrix and the forces of the reduced body as Python user functions, the
simple way to extend the reduced body, which the community uses - is the function
`FFRF._AddObjectFFRFreducedOrderWithUserFunctions(interface, exu, mbs, ...)` with `_UFmassFFRFreducedOrder` and
`_UFforceFFRFreducedOrder`, which read the data of the interface; the class keeps the methods
`AddObjectFFRFreducedOrderWithUserFunctions`, `UFmassFFRFreducedOrder` and `UFforceFFRFreducedOrder`, which call them
(#3726). `mbs.CreateFFRFReducedOrderObject` is the recommended function and imports the package when it is called.

## 6. Decisions

| # | decision |
|---|---|
| D1 | `importers.py` (`import` is a keyword); the exports in `meshExport.py` (maintainer 2026-12-08), first Abaqus. |
| D2 | `misc.py`, imported relatively inside the package, so it does not clash with `exudyn.misc`. |
| D3 | `CreateSolidFEM(mbs, fem, material, ...)` a function of `nonlinear.py`, `mbs` first as in the `mbs.Create...` functions. |
| D4 | The internal names of 1.13.6 dropped or made private at the move, not forwarded; `revisions.md` names the replacements. |
| D5 | `KirchhoffMaterial` keeps its name and lives in `ngsolveInterface.py`; every function also takes material items; deprecated since 1.15 (removed in 2031), as the material items cover all its uses. |
| D6 | The user-function path of the reduced-order FFRF and `CreateNonlinearFEMObjectGenericODE2NGsolve` are kept: the latter is the starting point of NGsolve-based implementations, `ObjectSolidFEM` the C++ way. |
| D7 | No dependency added for the importers: the formats are read by parsers of the package; no `meshio`, `gmsh` or `pypardiso`. |
| D8 | No `rotordynamics.py` in `exudyn.FEM`: the gyroscopic matrix stays in `CMS.py`; the Campbell diagram of a `FEMmodel` is computed by `exudyn.analysis.rotordynamics`, which `FEMmodel.ComputeCampbellDiagram` calls. |
| D9 | No computational homogenization; the unification meant is that of the implementation and its interface. |
| D10 | A VTU export is an option, not planned; it first needs the decision what is exported. |
| D11 | NumPy 2 is the standard: no NPY file mode, NPZ only. |
| D12 | SciPy is required by `exudyn.FEM`, imported at the top with a clear ImportError; the old CSR format of before 1.8.69 and its helpers are removed. |

`ngsolveInterface.py` rather than `NGsolve.py`, which on case-insensitive file systems is too close to `ngsolve`;
`CMS.py` and `FFRF.py` as abbreviations the coding style allows; mixins rather than wrapper methods (two places per
function) or module functions (100+ call sites changed).
