(sec-fem)=
# Finite elements

`exudyn.FEM` brings finite element meshes into multibody systems. A `FEMmodel` holds a mesh of solid elements - made
by the generators of the package or imported from Abaqus, Ansys, gmsh, NGsolve or Matrix Market files -, its named
sets of nodes, elements and element faces, and its materials. From the `FEMmodel`, Exudyn computes the mass and
stiffness matrices and the modes of the mesh, and adds the mesh to a system as a body of one of these kinds:

| body | what it is | for |
|---|---|---|
| [](#sec-item-objectffrfreducedorder), by `mbs.CreateFFRFReducedOrderObject` | a floating frame of reference with a few modes of the mesh, linear in the deformation, computed in C++ | bodies of small deformation in large motion - links, housings, shafts; tens of coordinates instead of those of the mesh |
| [](#sec-item-objectsolidfem), by `CreateSolidFEM` | the elements of the mesh, geometrically nonlinear, on material items | large deformations, plasticity, viscoelasticity, heat conduction, contact of the mesh |
| [](#sec-item-objectgenericode2), by `FEMmodel.CreateLinearFEMObjectGenericODE2` | the mass and stiffness matrices of the whole mesh | a linear model of a body that does not rotate as a whole |
| [](#sec-item-objectffrf), by `ObjectFFRFinterface` | all coordinates of the mesh in a floating frame | a reference solution of the reduced body, for small meshes |

The modes and the reduced body, and the solid finite elements, are on pages of their own:

```{toctree}
:maxdepth: 2

FEMmodes
FEMsolids
```

## The modules

| module | what it has |
|---|---|
| `exudyn.FEM` | `FEMmodel` with its data, its sets and materials, `SaveToFile` and `LoadFromFile`, the access to the matrices, `CreateLinearFEMObjectGenericODE2` |
| `exudyn.FEM.meshGenerators` | structured meshes without a mesher: blocks, extruded 2D quad meshes of profiles, cylinders, tubes and rotors |
| `exudyn.FEM.importAbaqus`, `.importAnsys`, `.importGmsh`, `.importers` | meshes, sets, materials and matrices of Abaqus, Ansys, gmsh and Matrix Market files |
| `exudyn.FEM.meshFromGeometry` | the mesh of a CAD geometry of `exudyn.geometry` with its named faces as sets |
| `exudyn.FEM.ngsolveInterface` | the import of meshes of NETGEN/NGsolve with their matrices, and NGsolve as backend of the modes |
| `exudyn.FEM.mesh` | node selection, node weights, surfaces and patches, faces of the elements, placing, merging and tying meshes, embedded points, `CheckMesh` |
| `exudyn.FEM.meshExport` | the export of a mesh with its sets and materials as an Abaqus input file |
| `exudyn.FEM.CMS` | the matrices, the eigenmodes, the Hurty-Craig-Bampton, inertia-relief and free-interface modes, the stress modes, the modal tools, `ObjectFFRFreducedOrderInterface` |
| `exudyn.FEM.stiffening` | the inertia loads of a moving frame and the geometric stiffening matrices of the reduced body |
| `exudyn.FEM.reducedNonlinear` | the geometrically nonlinear reduced body: the enriched basis (modal derivatives, nonlinear snapshots, `EnrichBasis`), the hyper-reduced force (`TrainECSW`) and the reduced SVK tensors |
| `exudyn.FEM.nonlinear` | `CreateSolidFEM`, `CreateSolidElementsFromFEM`, `InitialStressFromFunction`, `MeshEvaluator` |
| `exudyn.FEM.FFRF` | `ObjectFFRFinterface`, the full floating frame of reference formulation |

The functions are listed in the reference manual, {ref}`sec-module-fem` and the pages of its modules;
`exudyn.cFEM` ({ref}`sec-exudyn-cfem`) has the shape functions of the elements and the computations on meshes in
C++ that they use (`ShapeFunctions`, `LocalPosition`, `MeshJacobians`, `MeshNodalOutputs`, `MeshEvaluator`, ...).

(sec-fem-femmodel)=
## The FEMmodel

`fem = FEMmodel()` is an empty model. Its data are plain members: `nodes['Position']`, the reference positions of the
mesh nodes, which have three displacement coordinates each; `elements`, a list of blocks, each with arrays of the
element types `'Tet4'`, `'Tet10'`, `'Hex8'`, `'Hex20'`, `'Wedge6'`, `'Wedge15'`, `'Pyramid5'` in the node order of
Abaqus; `surface`, the triangles and quadrilaterals for drawing; `massMatrix` and `stiffnessMatrix` as SciPy sparse
matrices; the sets, the materials and the units in `metaData`; and the results, `modeBasis`, `eigenValues`,
`postProcessingModes` and `interfaces`. The layout is that of the constructor, {ref}`sec-fem-femmodel---init--`.

### Meshes from the generators

The generators make structured meshes of all seven element types, linear and quadratic, without a mesher; each
replaces the mesh of the `FEMmodel`, adds its surface and named node and surface sets of its faces, and is placed by
an optional homogeneous transformation:

- [`CreateBlockMesh`](#sec-fem-femmodel-createblockmesh): a block of cells, each a hexahedron or split into
  tetrahedra, wedges or pyramids;
- [`CreateExtrudedMesh`](#sec-fem-femmodel-createextrudedmesh): a 2D quad mesh extruded in layers, straight or along
  a screw motion (a bent profile, a helix); the quad meshes come from `QuadMeshStrip` (the wall of a profile),
  `QuadMeshBetweenLines` and `QuadMeshAxisAlignedPolygon` (L, T, U or C cross-sections), with the node sets of the
  edges of the quad mesh, `'bottom'` and `'top'`;
- [`CreateCylinderMesh`](#sec-fem-femmodel-createcylindermesh) and [`CreateRotorMesh`](#sec-fem-femmodel-createrotormesh):
  cylinders and tubes, and axisymmetric rotors of shafts, shoulders, disks and hollow shafts from a contour of
  segments, with an element set per segment and the sets of its cylindrical faces, e.g. bearing seats; a full
  section has a square core, so that no element degenerates at the axis.

### Imported meshes

| source | function | what is imported |
|---|---|---|
| NETGEN/NGsolve | [`ImportMeshFromNGsolve`](#sec-fem-femmodel-importmeshfromngsolve) | the mesh of Tet4 or Tet10 (`meshOrder=2`), the mass and stiffness matrices computed by NGsolve, the materials of the regions, node sets of the named boundaries |
| Abaqus | [`ImportFromAbaqusInputFile`](#sec-fem-femmodel-importfromabaqusinputfile) | the element blocks of a part, an instance or, with `typeName='Assembly'`, of all instances, placed by their transformations; `*Nset`, `*Elset` and `*Surface` as sets, the isotropic materials of the sections; `*Include` files |
| Abaqus | `ReadMassMatrixFromAbaqus`, `ReadStiffnessMatrixFromAbaqus` | the matrices of `*MATRIX OUTPUT`, mapped to the nodes by their labels |
| Ansys | [`ImportFromAnsysArchive`](#sec-fem-femmodel-importfromansysarchive) | an archive file (.cdb): the nodes, the solid elements, the components as sets and the isotropic materials; the text exports by `ReadMassMatrixFromAnsys`, ... |
| gmsh | [`ImportFromGmsh`](#sec-fem-femmodel-importfromgmsh) | a .msh file of version 4 ASCII, linear and quadratic elements, the physical groups as element, surface and node sets |
| CAD geometry | [`MeshFromGeometry`](#sec-fem-femmodel-meshfromgeometry) | the tetrahedra of netgen (without NGsolve) of the solids of an `exudyn.geometry` Geometry, Tet10 with the mid nodes on the exact surface; the named faces as node and surface sets, the solids as element sets, the type, axis and radius of the named faces in `metaData['geometry']` ({ref}`sec-geometry-meshing`) |
| Matrix Market | [`ReadMassMatrixFromMatrixMarket`](#sec-fem-femmodel-readmassmatrixfrommatrixmarket), `ReadStiffnessMatrixFromMatrixMarket` | the matrices of `.mtx` files, as many FEM programs write them, with an optional mapping of the rows to the node coordinates |

An imported mesh keeps the labels of its nodes in `metaData['nodeLabels']`; the nodes of Exudyn are numbered from 0.
Imported matrices are mapped to the coordinates of the nodes, three per node, by the node labels or by a `dofMapping`;
without them, Exudyn computes the matrices from the mesh, see {ref}`sec-fem-matrices`.

A mesh of several element types - hexahedra with wedges and pyramids, as an Abaqus part of C3D8, C3D6 and C3D5 or a
hex-dominant mesh of gmsh - is imported with one entry of `elements` per element block of the file, the element
numbers counting the blocks in their order; `GetSolidElementsByType` gives the elements of each type,
`ComputeMassAndStiffnessMatrices` and `CreateSolidFEM` take the mesh as it is. Elements of different types conform
where they share a face of the same nodes: the quadrilaterals of Hex8, Wedge6 and the base of Pyramid5 are bilinear,
the triangles of Tet4, Wedge6 and Pyramid5 linear. A block of hexahedra with a slice of wedges and a slice of pyramids
passes the patch test across the types, and its eigenfrequencies and static deflection converge with the element size
as those of the same cells of Hex8, with up to about twice their error in the modes that strain the triangles of the
wedges in their plane ([femMixedMeshImportTest.py](../../python/TestModels/fem/femMixedMeshImportTest.py)).

### Sets and materials

Node sets, element sets and surface sets - element faces as rows `[element, face]` - are named
(`AddNodeSet`, `AddElementSet`, `AddSurfaceSet`, `GetNodeSet`, ...), combined by `CombineSets` and saved with the
model. The generators and the imports create them; the geometric queries add more:
`GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInBox`, `GetNodesOnLine`, `GetNodesOnCylinder`, `GetNodesOnCircle`
({ref}`sec-module-fem.mesh`). A node set with weights, `GetNodeWeightsFromSurfaceAreas`, is the interface of a joint
or a support of the reduced body, see {ref}`sec-theory-cms-interfaces`.

`SetMaterial(material, elementSet)` stores a material item - usually [](#sec-item-materialsolidbasic) - for the mesh
or for an element set; the matrices, the stress modes and `CreateSolidFEM` take the stored materials when they are
given none. The imports of Abaqus, Ansys and NGsolve store the materials they read. The bodies of a mesh of several
materials show each material in a color: `SetMaterial(..., color=[r, g, b, a])`, or a color of a fixed list by the
order of the materials; `GetSurfaceFaceColors` gives the color of each face of `GetSurfaceFaceNodes`, the `faceColors`
of the reduced, the full linear and the FFRF bodies, and `CreateSolidFEM` gives the object of an element set the color
of its material. A contour plot replaces the colors.

### Checking, scaling, merging and tying

- [`CheckMesh`](#sec-fem-femmodel-checkmesh) checks a mesh before its matrices are computed: inverted and degenerate
  elements (by the scaled Jacobian at the corners and the centroid), nodes of no element, coincident nodes that were
  not merged, and the parts of the mesh that are not connected, which would give additional rigid body modes
  ([femCheckMeshTest.py](../../python/TestModels/fem/femCheckMeshTest.py)).
- [`ScaleGeometry`](#sec-fem-femmodel-scalegeometry): a mesh in mm, as of a model in mm-t-s, is scaled to m by
  `ScaleGeometry(1e-3)` before its matrices are computed with a material in SI; matrices imported in mm-t-s are kept
  with `keepMatrices=True` and converted by `ScaleMassMatrix(1e3)` and `ScaleStiffnessMatrix(1e3)`
  ([femScaleGeometryTest.py](../../python/TestModels/fem/femScaleGeometryTest.py)). `Transform` moves and rotates a mesh
  with its matrices.
- [`ConvertToQuadraticElements`](#sec-fem-femmodel-converttoquadraticelements) turns a linear mesh into a quadratic
  one - Tet4 into Tet10, Hex8 into Hex20, Wedge6 into Wedge15 - with one mid node per edge, shared by the elements at
  the edge and by quadratic elements already in the mesh; the mid nodes lie on the straight edges, so a curved
  surface keeps the facets of the linear mesh, while the generators place them on the circles. The element and
  surface sets stay, the node sets get the mid nodes of their edges, and the matrices and modes are deleted
  ([femQuadraticElementsTest.py](../../python/TestModels/fem/femQuadraticElementsTest.py)).
- [`ConvertToTetrahedra`](#sec-fem-femmodel-converttotetrahedra) splits the hexahedra, wedges and pyramids of a mesh
  into tetrahedra - Hex8, Wedge6 and Pyramid5 into Tet4, Hex20 and Wedge15 into Tet10 -, for a material with a
  history, which the tetrahedra take; the quadrilaterals are split by their diagonal from the corner of the smallest
  node number, so that neighbours conform. The element, node and surface sets stay
  ([femConvertToTetrahedraTest.py](../../python/TestModels/fem/femConvertToTetrahedraTest.py)).
- [`Merge`](#sec-fem-femmodel-merge): parts meshed separately with matching faces become one mesh - the nodes,
  elements, sets and matrices of the other part are added, and `MergeCoincidentNodes` joins the nodes at the same
  position ([femMergeMeshesTest.py](../../python/TestModels/fem/femMergeMeshesTest.py)).
- [`TieSurfaces`](#sec-fem-femmodel-tiesurfaces)`(slaveSurfaceSet, masterSurfaceSet, tolerance)` ties parts whose
  faces do not match: each node of the slave faces follows the point of the master faces it lies on,
  $\mathbf{u}_s = \sum_k N_k \mathbf{u}_{m,k}$ with the shape functions of the master face - the triangles and
  quadrilaterals of every element type. A linear field is reproduced; a constant stress across the tie (the patch
  test) only where the slave faces subdivide the master faces, as the tie of the nodes transfers the forces of the
  slave faces approximately otherwise. The tie is a set of constraints $\mathbf{C}\mathbf{u} = \mathbf{0}$, which
  `ComputeEigenmodes`, `ComputeEigenmodesWithBoundaryNodes`, `ComputeHurtyCraigBamptonModes` and `CheckStaticResponse`
  add to their sparse solves, so that the modes are those of one body; the mass and stiffness matrices remain those
  of the separate parts, and a model built from the matrices (`ObjectGenericODE2`, `CreateSolidFEM`) does not contain
  the tie ([tieSurfacesTest.py](../../python/TestModels/fem/tieSurfacesTest.py),
  [tieSurfacesQuadTest.py](../../python/TestModels/fem/tieSurfacesQuadTest.py)).

### Surfaces, faces and points

`VolumeToSurfaceElements` computes the surface of the solid elements, with the 6-node triangles of a quadratic mesh,
for the node weights. The bodies of a mesh draw the faces of
[`GetSurfaceFaceNodes`](#sec-fem-femmodel-getsurfacefacenodes), the `triangleMesh` of the reduced and the full bodies:
the faces of the elements with their mid nodes, curved for the quadratic types, the quadrilaterals as two triangles
whose diagonal is not drawn, so that `view0.scene.showMeshEdges` shows the edges of the mesh only
([femMeshDrawingTest.py](../../python/TestModels/fem/femMeshDrawingTest.py)). [`GetSolidSurfaceFaces`](#sec-fem-femmodel-getsolidsurfacefaces) gives the
faces of the surface as rows `[element, face]`, and [`GetSolidSurfacePatches`](#sec-fem-femmodel-getsolidsurfacepatches)
its connected patches - faces sharing an edge whose normals differ by no more than a feature angle -, the candidates
for interfaces and surface sets, e.g. a cylindrical bore
([femSurfacePatchesTest.py](../../python/TestModels/fem/femSurfacePatchesTest.py)). `GetSolidElementFaces` and
`GetSolidElementFaceNodes` give the faces of the elements and their nodes, for the surface markers of a pressure,
{ref}`sec-theory-solids-pressure`.

[`GetSurfaceLoadVector`](#sec-fem-femmodel-getsurfaceloadvector)`(surfaceSet, pressure, traction)` turns a pressure
$p$ (positive into the body) and a traction $\mathbf{t}$ (a force per area) on the faces of a surface set into the
consistent nodal loads $\mathbf{f}_i = \int N_i (-p\,\mathbf{n} + \mathbf{t})\,dA$ of the reference configuration, for
the faces of every element type with the integration points of `LoadSurfacePressure`: a 6-node triangle gives its
load to its mid nodes only, an 8-node quadrilateral $-1/12$ of it to each corner and $1/3$ to each mid node. The vector
of all nodes is the load of a model of the full mesh (`forceVector` of the `ObjectGenericODE2` of
`CreateLinearFEMObjectGenericODE2`, or nodal loads on `CreateSolidFEM`), a load vector of the modes
(`ComputeInertiaReliefModes`, `CheckStaticResponse`), or, as $\mathbf{\Phi}^T\mathbf{f}$, the modal load of the
reduced body; a pressure that follows the deformation is `LoadSurfacePressure`
([femSurfaceLoadTest.py](../../python/TestModels/fem/femSurfaceLoadTest.py)).

A point inside the mesh, which moves with the deformed body, is a `MarkerSuperElementPosition` on the nodes of the
element containing the point, weighted by the values of its shape functions there;
[`GetEmbeddedPoint`](#sec-fem-femmodel-getembeddedpoint) returns them, for a sensor, a load or a joint inside a body,
for every element type: the natural coordinates of the point come from the Newton inverse map of the element,
`exudyn.cFEM.LocalPosition`, the weights from `exudyn.cFEM.ShapeFunctions`
([femEmbeddedPointTest.py](../../python/TestModels/fem/femEmbeddedPointTest.py),
[femEmbeddedPointTypesTest.py](../../python/TestModels/fem/femEmbeddedPointTypesTest.py)).

### Export, saving and loading

[`ExportToAbaqusInputFile`](#sec-fem-femmodel-exporttoabaqusinputfile) writes the mesh, its sets and its materials as
an Abaqus input file, optionally with a step of the eigenfrequencies and one that writes the matrices - to compute or
check a mesh of Exudyn in Abaqus ([abaqusExportTest.py](../../python/TestModels/fem/abaqusExportTest.py)). An import or a
computation of modes may take long: `SaveToFile` and `LoadFromFile` store and restore all data of the `FEMmodel`,
with the matrices and the modes.

(sec-fem-matrices)=
## The matrices

[`ComputeMassAndStiffnessMatrices`](#sec-fem-femmodel-computemassandstiffnessmatrices)`(material)` computes the mass
and stiffness matrices of the mesh from the element formulas of one `ObjectSolidFEM` of the whole mesh, linear, in
C++ and without NGsolve, for all element types and meshes of several types, with one material or one per element set;
its options are those of the elements, the number of integration points of the tetrahedra, `enforceFullIntegration`
of the other types and `lumpedMass` (see {ref}`sec-theory-solids-integration`). `ImportMeshFromNGsolve` computes the
matrices by NGsolve instead, and the imports of Abaqus, Ansys and Matrix Market files read those of the other program.
With `prestressState`, the displacements of the mesh nodes, e.g. of a static solve of the mesh by `CreateSolidFEM`,
the stiffness matrix is the tangent of the nonlinear kinematics at that state (of `MeshEvaluator` below, elastic
materials, with `meanDilatation` for Mooney-Rivlin), with the geometric stiffness of its stress: the modes and the reduced bodies then see the prestress, e.g. a membrane tension that raises the bending
frequencies of a plate ([femPrestressedStiffnessTest.py](../../python/TestModels/fem/femPrestressedStiffnessTest.py)).

The nonlinear element formulas themselves are available without a system:
`MeshEvaluator(fem, material)` of `exudyn.FEM.nonlinear` evaluates the elements of `ObjectSolidFEM` and
`ObjectSolidElement` of a mesh of any types at the displacements $\mathbf{u}$ of its nodes, geometrically nonlinear,
elastic and at rest, in C++ and in parallel, with the integration rules of `CreateSolidFEM`:

| function | what it gives |
|---|---|
| `InternalForces(u)`, `StrainEnergy(u)` | the internal forces $\mathbf{f}(\mathbf{u})$ and the strain energy, whose gradient they are |
| `TangentStiffness(u)` | $\mathbf{K}_T(\mathbf{u}) = \partial\mathbf{f}/\partial\mathbf{u}$, sparse; the linear stiffness matrix at $\mathbf{u} = \mathbf{0}$ |
| `TangentDirectionalDerivative(u, v)` | $\frac{d}{d\varepsilon}\mathbf{K}_T(\mathbf{u} + \varepsilon\mathbf{v})$ at $\varepsilon = 0$, by central differences of the element tangents: exact to round-off for St. Venant-Kirchhoff, whose tangent is quadratic in $\mathbf{u}$ |
| `IntegrationPointStresses(u)`, `GeometricStiffness(stress)` | the second Piola-Kirchhoff stress at the integration points, and the geometric stiffness $\mathbf{K}_G$ of a given stress per point, the stress part of the tangent |
| `ProjectedElementForces(Psi, Q)` | per element $e$ and snapshot $\mathbf{q}_s$ the projected element forces $\mathbf{\Psi}_e^T\mathbf{f}_e(\mathbf{\Psi}_e\mathbf{q}_s)$, the matrix of the training of a hyper-reduction by element weights |

These are the ingredients of the nonlinear reduced bodies - the modal derivatives
$\mathbf{K}_0\boldsymbol{\theta}_{ij} = -\frac{d}{d\varepsilon}\mathbf{K}_T(\varepsilon\boldsymbol{\psi}_j)\,\boldsymbol{\psi}_i$, the
hyper-reduction of the forces - and of the stiffening of a prestress, `ComputeGeometricStiffeningMatrices` and
`ComputeParametricStiffeningMatrices` take their tangents from it; a static solution by Newton on
`InternalForces` and `TangentStiffness` equals that of the static solver on `CreateSolidFEM`. The tangent of a mesh
of 70000 coordinates takes 0.05 to 0.08 s on 32 cores, 15 to 20 times less than through a system of `CreateSolidFEM`
([femMeshEvaluatorTest.py](../../python/TestModels/fem/femMeshEvaluatorTest.py)).

The computations on the matrices - the eigenmodes, the Hurty-Craig-Bampton modes and the stress modes - factorize
large sparse matrices, and choose how:

- `backend='native'` (the default) factorizes with SciPy;
- `backend='pardiso'` factorizes with Intel MKL PARDISO (`exudyn.solver.SparseFactorization`), ordered by METIS and in parallel, which the user installs
  (`pip install mkl`): many times faster than SciPy on large meshes and for meshes of some 100k coordinates, where the
  factorization of SciPy runs out of memory ([sparseFactorizationTest.py](../../python/TestModels/solvers/sparseFactorizationTest.py));
- `backend='ngsolve'` uses the sparse Cholesky factorization of NGsolve, in parallel, several times faster than SciPy
  for large meshes, for any mesh; the stress modes then need a mesh of `ImportMeshFromNGsolve`
  ([NGsolveBackendTest.py](../../python/TestModels/fem/NGsolveBackendTest.py)).

The modes are the same, to round-off, for all choices. SciPy is the default because it needs no further package.

## Examples

| example | what it shows |
|---|---|
| CMStutorial.py, NGsolveCMStutorial.py | the hinge of {ref}`sec-theory-cms`: eigenmodes, Hurty-Craig-Bampton modes and the reduced body, meshed by `CreateExtrudedMesh` or by NETGEN |
| CMSexampleCourseNative.py, CMSexampleCourse.py | a link with a bolt and a hole as interfaces, hinged and swinging under gravity, without and with NGsolve |
| the notebook {doc}`tutorialFFRF </docs/generated/notebooks/tutorialFFRF>` | a flexible body of the floating frame of reference formulation, step by step |
| NGsolvePostProcessingStresses.py | a flexible pendulum of a reduced body with its stress modes |
| NGsolveLinearFEM.py | a linear finite element body, `ObjectGenericODE2` |
| solidFEMCantilever.py, solidFEMPlasticClip.py | nonlinear tetrahedra against a geometrically exact beam; plastic clips bent beyond the yield stress |
| demos/flexibleBoomNGsolve.py, demos/ballOnRubberMat.py | a crane boom reduced by Hurty-Craig-Bampton modes; a ball rolling on a mat of Neo-Hooke tetrahedra |

The examples are in `python/Examples`. The test models cited on the pages of this chapter, in `python/TestModels`, are
the shortest models of each function, e.g. femMeshGeneratorsTest.py, femRotorMeshTest.py, gmshImportTest.py,
ansysArchiveImportTest.py and abaqusSetsImportTest.py for the meshes.
