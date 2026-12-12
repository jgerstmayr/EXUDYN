# Solid elements beyond the tetrahedra: Hex8, Hex20, Wedge6, Wedge15, Pyramid5

The design note of plan step RG15.8: the hexahedra, wedges and pyramids in C++ as the single element
`ObjectSolidElement` (and the `FEMmodel` functions on them), so that the meshes of Abaqus, gmsh, Ansys and of `FEMmodel.CreateExtrudedMesh` are
computed as they are, without a split into tetrahedra. Written 2026-12-08 (1.14.184.dev1) from the code of the
tetrahedra; the sub-steps are in the plan.

| part | state | plan |
|---|---|---|
| section 2, the folder `src/Solids/` and the table of the element types | the folder and the table of Tet4 and Tet10 built 2026-12-08 (#3955); the sizes of 20 nodes and 27 points and the checks per type built 2026-12-08 | RG15.8.1, RG15.8.2 done |
| section 3, the elements | Hex8 as `ObjectSolidElement` built 2026-12-08, the single element shared with the tetrahedron in `src/Solids/SolidSingleElement.h`; Hex20, Wedge6, Wedge15 and Pyramid5 built 2026-12-09; the default rules and `enforceFullIntegration` built 2026-12-09 | RG15.8.3 to RG15.8.6, RG15.8.11, RG15.8.12 done |
| section 4, what stays with the tetrahedra | built 2026-12-09: the history refused at `Assemble` naming the type, `StrainPlasticLocal` refused also at the integration points, every output tested per type and rule, `MeshNodalOutputs` per type | RG15.8.7 done |
| section 5, the `FEMmodel` functions and mixed meshes | decision 1 taken 2026-12-08: `ObjectSolidElement`; built 2026-12-09: the element numbers and the elements per type, the faces per type, `CreateSolidFEM`, the matrices, the postprocessing modes, the surface sets of the generators; `GetEmbeddedPoint` and `TieSurfaces` for every type built 2026-12-09 | RG15.8.8 (part), RG15.8.9, RG15.8.10, RG15.8.13, RG15.8.14 done |
| decision 1, option (b): one `ObjectSolidFEM` of all types | built 2026-12-11/12 after the evaluation of RG15.11: `CreateSolidFEM` creates one object of any mix, with the static, implicit and explicit solvers (FEMredesign.md S7) | RG15.11.1 to RG15.11.5 done |

---

## 1. The tetrahedra today

- `src/Solids/SolidKernel.h` and the headers it includes (namespace `Solids`, alias `SolidTetrahedron`, all inline) are shared by
  `ObjectSolidTetrahedron` and `ObjectSolidFEM`: the shape functions, the natural coordinates of the nodes, the
  integration rules (1, 4, 5 points; 14 for the mass), `ReferenceData` (gradients and weights per point, the lumped
  mass), `ElementForces` (the material laws, thermal strain, J2 plasticity, Maxwell, mean dilatation, analytic
  Jacobians), the outputs (`PointFieldAt`, `StrainOrStress`), heat conduction, the distributed loads and the faces
  (`FaceNodes`, pressure and convection on triangles).
- `ObjectSolidFEM` takes the element type from the number of columns of `elementNodes` (4 or 10) and passes `nNodes`
  to every kernel call; no templates. `PreCompute` stores the gradients and weights per element; the loops of forces,
  Jacobians, mass and heat after it do not depend on the type. One type per object; several element sets are several
  objects on shared nodes.
- Fixed sizes: `maxNodes = 10`, `maxCoordinates = 30`, `maxPoints = 5` and local arrays sized by them.
- The checks of `src/System/checkPreAssembleConsistenciesObjects.cpp` accept 4 or 10 columns, the point counts
  {0, 1, 4, 5}, the faces 0..3.
- Python: `ComputeMassAndStiffnessMatrices` builds `CreateSolidFEM` objects with `linearKinematics=True` and calls
  `ComputeLinearizedSystem` - the elements in C++ are all it needs; `ComputePostProcessingModes` uses
  `exudyn.cFEM.MeshNodalOutputs` (4/10 columns). `GetSolidElements`, `GetSolidElementFaces`,
  `TieSurfaces`, `GetEmbeddedPoint` and `CreateSolidFEM` know tetrahedra only; `VolumeToSurfaceElements` and the
  imports know all seven types.

## 2. The folder and the table of the element types

The number of nodes tells the type (4, 5, 6, 8, 10, 15, 20 are distinct), so `nNodes` stays the key in every kernel
signature. New folder `src/Solids/`, header-only like the kernel today; the item files stay in `src/ImplObjects/`:

| file | contents |
|---|---|
| `SolidElementTypes.h` | `SolidElementType` and per type a `SolidElementInfo`: natural coordinates of the nodes, the corners for the orientation, the faces S1, S2, ... (corners and mid nodes), the default rules of the forces and of the mass, the allowed point counts, whether plasticity and history are allowed |
| `SolidShapeFunctions.h` | the shape functions and derivatives of the seven types |
| `SolidIntegrationRules.h` | the rules keyed by (type, number of points), with `EXUmath::SetGaussIntegrationRule` for the tensor products |
| `SolidFaces.h` | the face nodes, the shape functions and rules of the faces (Tri3, Tri6, Quad4, Quad8), face mass and pressure forces |
| `SolidKernel.h` | the kernel of today without the above (renamed from `SolidTetrahedronKernel.h`) |
| `SolidObjects.h` | moved from `src/ImplObjects/` |

The build list is `msvc/cppsrc.vcxproj` (`tools/gen_sources.py` derives `sources.json` from its `ClCompile`
entries); headers need only their `ClInclude` entries for Visual Studio.

Sizes: `maxNodes = 20`, `maxCoordinates = 60`, `maxPoints = 27`, `maxFaceNodes = 8`. An element matrix grows from 900
to 3600 values (28.8 kB); 3-4 per call plus the local arrays, about 150 kB of stack per thread - acceptable, but
measured (RG15.8.2) on a Tet10 mesh, whose results stay the same to the bit.

## 3. The elements (node order of Abaqus)

| type | natural coordinates | force rule (full; reduced; others) | mass rule | faces |
|---|---|---|---|---|
| Hex8 (C3D8) | [-1, 1]^3, trilinear | 2x2x2 (8), the default; none; 3x3x3 | 3x3x3 | 6 Quad4, 2x2 |
| Hex20 (C3D20) | serendipity | 3x3x3 (27); 2x2x2 as C3D20R, the default | 3x3x3 | 6 Quad8, 3x3 |
| Wedge6 (C3D6) | (L1, L2) x [-1, 1] | 3 x 2, the default; 1 triangle point x 2 | 3 x 2 | 2 Tri3, 3 Quad4 |
| Wedge15 (C3D15) | (L1, L2) x [-1, 1], quadratic | 3 x 3, the default; 3 x 2; 6 x 3 | 6 x 3 | 2 Tri6, 3 Quad8 |
| Pyramid5 (C3D5) | the hexahedron collapsed to the apex (Duffy): N_i = (1 + a_i a)(1 + b_i b)(1 - c)/8 for the base, N_4 = (1 + c)/2; linear on the triangles, conforming with Tet4 and Hex8 | 2x2x2 Gauss in (a, b, c), the default; none; 3x3x3 | 3x3x3 | Quad4 base, 4 Tri3 |

The default rules and `enforceFullIntegration` (decided 2026-12-09, #3982, replacing the flag `reducedIntegration` of
#3973): no common rule fits all types, so each type has its default - the reduced rule of Hex20 (C3D20R), the full rule
of the others -, `enforceFullIntegration` chooses the full rule of every type, `numberOfIntegrationPoints` (0: the
default or, with the flag, the full rule) any rule of the type, and the flag together with a point count is refused at
`Assemble`. Hex8 and Pyramid5 have no reduced rule - one point would need an hourglass control. The zero-energy modes
of the stiffness, counted 2026-12-09 on affine and distorted blocks of `CreateBlockMesh` (six are the rigid body modes):

| rule | one element | one cell (two wedges) | a row of 2, 3, 4 cells | 2 x 2 x 1, 3 x 3 x 1, 5 x 1 x 2, 2 x 2 x 2, 10 x 2 x 2 cells |
|---|---|---|---|---|
| Hex20, 8 points | 12 | 12 | 9; 8 to 10; 10 to 11 | 6 |
| Wedge6, 2 points | 7 | 6 | 6 | 6 |
| Wedge15, 6 points | 9 | 7 (affine), 6 (distorted) | 6 | 6 |
| every full rule | 6 | 6 | 6 | 6 |

The reduced Hex20 keeps its spurious modes in a single element and a row of elements (one cell in two directions),
the known limitation of C3D20R; Wedge6 and Wedge15 keep theirs in a single element, Wedge15 also in a cell of two
wedges, so their default stays the full rule. `ObjectSolidTetrahedron` has no flag.

The pyramid: det J has the factor (1 - c)^2 and is zero at the apex; for an affine pyramid all integrands are
polynomial and the rules exact (8 and 27 points give the same stiffness). Nodal outputs at the apex by the point
field, not by evaluating there (`IsSingularPoint`, c = 1 within 1e-12). The faces of C3D5 are those of Abaqus,
orientation included: base S1, then the triangles 0-1-4, 1-2-4, 2-3-4, 3-0-4 (checked 2026-12-09 against the
Abaqus documentation, *Three-dimensional solid element library*).

Hex8 locks in bending with full integration; its tests compare with fine references, not with Hex20. Incompatible
modes (C3D8I) and B-bar beyond `meanDilatation` are not planned.

## 4. What stays with the tetrahedra

J2 plasticity, the Maxwell history and the history output raise for the other types (in `PreCompute` and in the
consistency check, with a message naming the types); thermal strain, the user law without history, mean dilatation,
initial stress, the distributed loads, pressure and convection are generic. The outputs at a local position, at the
nodes and at the integration points work per type and rule through `PointFieldAt` (the field linear in the natural
coordinates fitted to the points, along the line of the two points of the reduced Wedge6; of the pyramid in the
coordinates of the collapsed hexahedron); `MeshNodalOutputs` takes the seven types with their default rules.
History for the other types - a data node per element as for `ObjectSolidTetrahedron` - is not built: the kernel
would carry it, the object would need `dataNodeNumber` and its tests; left for the history of an `ObjectSolidFEM` of
several types (FEMredesign.md), open for a decision. `ObjectSolidTetrahedron` stays a single
tetrahedron; `ObjectSolidElement` takes the five other types.

## 5. The FEMmodel functions and mixed meshes

`GetSolidElements` keeps its result for one type; `GetSolidElementFaces`, `TieSurfaces` (quad master faces by a
Newton inverse map), `GetEmbeddedPoint`, `CreateSolidFEM`, `ComputeMassAndStiffnessMatrices`,
`ComputePostProcessingModes` and the surface sets of the generators go per type.

Built 2026-12-09 (#3984): the element numbers of a mesh count the elements of all blocks of `elements` in their order,
in a block the types in their order - the numbering of `ImportFromAbaqusInputFile` and `ExportToAbaqusInputFile`, of
the element and the surface sets; `GetSolidElementsByType(elementSet)` gives `{type: (elementNumbers, elements)}`, in
an element set numbered by the position in the set (as `GetSolidElements(elementSet)` numbered its rows);
`GetSolidElements(elementSet, elementType)` the elements of a mesh of one type or of the type given;
`GetSolidElementFaces` the faces S1, S2, ... of every type from a Python table of the faces, the same as
`SolidElementTypes.h` (`_solidElementFaces` in `mesh.py`); `CreateSolidFEM` an `ObjectSolidFEM` per tetrahedral type
and an `ObjectSolidElement` per other element, returning the list of the objects for a mesh with other types, and
refusing the parameters of the tetrahedra only (history nodes, heat equation, initial stress, temperatures, convection)
for such a mesh; `ComputeMassAndStiffnessMatrices` with `enforceFullIntegration`; `ComputePostProcessingModes` by
`MeshNodalOutputs` per type, the nodal averages of the types weighted by their elements at the node.
`GetSolidElementFaceNodes` gives the faces of every type, of one size per array (RG15.10.5, #3985).
`GetEmbeddedPoint` takes every type (2026-12-09, #3989): the shape functions of `SolidShapeFunctions.h` bound as
`exudyn.cFEM.ShapeFunctions`, the Newton inverse map from the centroid of the element as
`LocalPosition` (`src/Pymodules/PySolidShapeFunctions.h`), with the depth of the point in the element
(`Solids::LocalDepth`) to choose among the elements of a face; the tetrahedra go the same way. `TieSurfaces` takes
the master faces of every type (2026-12-09, #3990): the rows of `GetSolidElementFaceNodes` per face size, the closest
point of a face by Gauss-Newton kept in the face, `exudyn.cFEM.FaceClosestPoint`, the weights by
`FaceShapeFunctions` (the face shape functions of the pressure, `Solids::FaceShapeFunctions`); one entry of `ties`
per face size, so that `masterNodes` and `weights` stay rectangular. The tie of the nodes passes the patch test only
where the slave faces subdivide the master faces (a tie of the face integrals, mortar, would pass it always).

**Decision 1: a mesh of several element types.**

- (a) One `ObjectSolidFEM` per element type on shared nodes (as several element sets today): `elementNodes` stays a
  rectangular matrix, little C++ change; but the mesh nodes are numbered per object, so the superelement markers, the
  interfaces of the reduced bodies and the outputs of the body see one part only.
- (b) One `ObjectSolidFEM` with blocks (offsets per element of the gradients, the initial stress, the node count): the
  clean model of an imported mesh, markers across all types; more C++ change.
- (c) (a) now, each object with the full node list (unused nodes without mass accepted), (b) later if markers
  across the types are needed.

Decided by the maintainer 2026-12-08: the new types are built first as a **single element**, as
`ObjectSolidTetrahedron`: one new item `ObjectSolidElement` for Hex8, Hex20, Wedge6, Wedge15 and Pyramid5, the type
from the length of `nodeNumbers` (5, 6, 8, 15, 20). Slower than a mesh object, but needed anyway (single elements on
the nodes of a mesh, embedded points). `ObjectSolidFEM` stays with Tet4 and Tet10; a mesh of the other types is a set
of `ObjectSolidElement` on its nodes, added by `CreateSolidFEM` beside an `ObjectSolidFEM` of its tetrahedra, so that
the matrices and the modes come from `ComputeLinearizedSystem` as today. An `ObjectSolidFEM` of all seven types -
option (b), with the types per element, an array `elementTypes` and the per-element fields - is sketched in
FEMredesign.md (RG15.8.10) and built later.

`ObjectSolidElement` follows `ObjectSolidTetrahedron`: `nodeNumbers`, `materialNumber`, `integrationPoints` (0: the
default of the type), `initialStress`, `meanDilatation`, `linearKinematics`, the convection faces, the outputs; no
`dataNodeNumber` (plasticity and history stay with the tetrahedra, section 4) and no pressure faces (RG15.10: the
pressure becomes a load through `MarkerNodesSurface`). Its C++ calls the same kernel with `nNodes`.

## 6. Tests

Per type: the patch test (a distorted mesh, a linear displacement on the boundary, the stresses constant to 1e-10),
a rigid rotation without forces, the analytic against the numerical Jacobian, the pressure resultant p A; the
eigenfrequencies of the meshes of `CreateExtrudedMesh` against those of their tetrahedral splits and of fine
references; the tetrahedral tests (`solid*`, `fem*`, `userTetrahedronTest`, `materialSolidUser*`,
`contactSoftSolidSphere`, `NGsolveTetrahedraImportTest`) unchanged to the bit through every sub-step; at the end a
mesh of mixed types imported from Abaqus or gmsh - built 2026-12-10 (#4035): `femMixedMeshImportTest.py`, a block of
hexahedra with a slice of wedges and a slice of pyramids against its all-Hex8 counterpart, the measurements in
`internals/solidTetrahedra.md` section 10, which is the internals page of all solid elements (the file name kept).
