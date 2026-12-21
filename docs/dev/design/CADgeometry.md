# CAD geometry: import, named regions and the link to FEM

A design note of a new submodule for solid and boundary-representation (B-rep) geometry: STEP import and export,
queries and names of faces, edges and solids, mass properties, tessellation for graphics, and the hand-over to the
mesh generation of `exudyn.FEM`. It is planned together with [FEMredesign.md](FEMredesign.md), because the named
regions of the geometry become the node, element and surface sets of the mesh and from there the boundary
conditions, joints, CMS interfaces and contact surfaces. Section 7 lists what FEMredesign.md must keep open or change.
Package facts checked on 2026-12-05 (section 11); netgen.occ evaluated feature by feature in
[netgenOCC.md](../internals/netgenOCC.md) (section 12, with the proposed steps).

---

## 0. Summary

- **A new submodule `exudyn.geometry`** holds the geometry: import (STEP, BREP; triangle meshes such as STL only as
  surfaces, read by `graphics`), scripted construction, topology queries, names, mass properties, tessellation. The mesh stays in `exudyn.FEM`.
- **The seam is a `Geometry` object with named entities.** `fem.MeshFromGeometry(geo, ...)` is the only function
  that knows both sides; each named face becomes a node set and a surface set, each named solid an element set.
- **Primary backend: `netgen.occ`** (OpenCascade inside the pip package `netgen-mesher`), which Exudyn's NGsolve
  examples use today. It reads and writes STEP with face names, selects faces, computes mass properties and meshes
  with TET4/TET10, without NGsolve.
- **Optional backends**, each imported at the point of use: gmsh (meshing, hexahedra; with FEM), OCP via build123d
  or CadQuery (scripted CAD), trimesh (triangle mesh formats). The methods of `Geometry` depend on the backend as
  little as possible, so that another backend can follow. Nothing becomes mandatory (CLAUDE.md rule 6).
- **AI-workability is a requirement, not an extra**: every entity is reachable by name and by a geometric query, the
  geometry describes itself as text and as a dict, and a selection is a line of a script, never a GUI pick.
- **NVIDIA**: the Omniverse CAD converters are not usable from a pip-installed package; OpenUSD (`usd-core`) and
  NVIDIA's open B-rep kernel `usd-brep` are watched, not adopted (section 8).

---

## 1. Purpose and scope

In scope:
- reading solids and their B-rep (faces, edges, vertices, solids, assemblies) from STEP and BREP files, and triangle
  meshes from STL, OBJ, PLY, glTF;
- scripted construction of solids, so that a model is a reproducible script;
- names: kept from the file, given by queries in a script, written back to STEP;
- queries: by name, surface type, normal, axis, radius, position, box, adjacency; bounding box, area, volume, mass,
  center of mass and inertia;
- the hand-over to FEM meshing (TET4/TET10, later hexahedra) with named sets;
- tessellation for the renderer, with the exact feature edges;
- shapes for rigid bodies (inertia), joints (axes of cylindrical faces), surface markers and contact.

Not in scope: a CAD modeler of Exudyn's own, parametric feature trees, GUI picking, healing of broken files beyond
what the backend does, a mesher of Exudyn's own.

---

## 2. What exists today

| where | what | geometry kind |
|---|---|---|
| Examples `NGsolveOCC*.py`, `NGsolveGeometry.py`, `netgenSTLtest.py`, `NGsolvePistonEngine.py` | `netgen.occ` scripted solids, faces named by `faces.Max(Y).name = ...`, meshed by `OCCGeometry(...).GenerateMesh` | B-rep (user code) |
| `FEM/ngsolveInterface.py` | `ImportMeshFromNGsolve(mesh, ..., boundaryNamesList)`, `CreateNGsolveBoundaryNodeSets` (`GetNodesOfNGsolveBoundary` deprecated): the boundary names of an NGsolve mesh become node sets | mesh with names |
| `FEM/importers.py` | Abaqus `.inp` (nodes, one element block, surface triangles), Ansys text exports | mesh |
| `FEM/mesh.py` | `GetNodeAtPoint`, `GetNodesInPlane`, `GetNodesInCube`, `GetNodesOnLine`, `GetNodesOnCylinder`, `GetNodesOnCircle`, `GetNodeWeightsFromSurfaceAreas`, `VolumeToSurfaceElements`; `CreateBlockMesh` (`FEM/meshGenerators.py`) | mesh, by coordinates |
| `FEM/CMS.py` | `GetInterface(nodeList, weights, fields)`: frame and polynomial fields of an interface (FlexibleIE, PolynomialIE) | mesh |
| `graphics.py` | `FromSTLfile` (with `density`: mass, COM, inertia of the enclosed volume), `FromSTLfileASCII`, `ExportSTL`, `FromPyMeshlabFile` (pymeshlab), `NGsolveMesh2PointsAndTrigs`, `FromPointsAndTrigs`, `OrientTriangles`, `BoundingBox` | triangles |
| `robotics/urdfImport.py` | `ReadColladaMesh`, `CompleteInertiasFromMeshes`, `ConvexHullOfMesh`, `FitCapsulesToMesh` | triangles |
| `surfaces.py` | `PlanePatch`, `CylinderPatch`, `SpherePatch`, `BezierPatch`, `GregoryTrianglePatch` for the surface markers | analytic patches |
| `mainSystemExtensions.py` | a docstring example with `netgen.occ.Box` | - |

What is missing: no STEP import outside user code with netgen; names reach FEM only as node sets of the NGsolve path,
not as surface sets; no exact mass properties or axes from B-rep; the selection of mesh nodes by coordinates repeats
in every example what the geometry already knows; no text description of an imported geometry.

The bounds: numpy is the only mandatory dependency (CLAUDE.md rule 6), the zero-dependency build (DECISIONS.md D4),
SciPy required by `exudyn.FEM` and no `meshio`, `gmsh` or `pypardiso` for the FEM importers
(internals/femPackage.md, D12 and D7).

---

## 3. Requirements

1. **Formats**: STEP (AP203/AP214/AP242) and BREP read with topology and names; STEP written; STL, OBJ, PLY, glTF read
   as triangle meshes.
2. **Only external Python packages**, optional, failing at the point of use with an `ImportError` that names the pip
   command; no C++ dependency of Exudyn.
3. **Names travel**: a name given in the CAD system or in the script reaches the FEM sets, the interfaces, the
   contact surfaces and the graphics.
4. **AI-workable**:
   - every entity reachable by name and by a geometric query, never only by an index that changes with the file;
   - `Describe()` gives a short text, `Summary()` a JSON-able dict: counts, units, bounding box, mass properties,
     the named entities and per face its type, area, center, normal or axis and radius;
   - a selection that matches nothing, or more than expected, raises an error that lists the candidates;
   - results ordered deterministically, so two runs print the same text;
   - an image without a window (the raytracer of the renderer) to check the geometry;
   - selections stay in the script; names are written to STEP, so a later run needs no picking.
5. **Units**: SI inside; the file unit read or given (`scale`), stated in the summary.
6. **Python 3.11-3.15, Windows, Linux, macOS** where the backend has wheels; tests skipped without the backend.
7. **Small**: the module is a thin layer over the backend, a few hundred lines; no copy of the backend's API.

---

## 4. Package survey

| package | license | pip wheels (checked 2026-12-05) | size per wheel | B-rep, STEP | meshing | maintenance |
|---|---|---|---|---|---|---|
| **netgen-mesher** (`netgen.occ`) | LGPL-2.1; OCCT 7.8.1 in `netgen-occt` (LGPL-2.1 with exception) | 6.2.2608: CPython 3.10-3.14, Windows x64, Linux x64, macOS universal2 | 8-11 MB plus `netgen-occt` | STEP read with face names, `WriteStep`, `WriteBrep`, booleans, `Glue`, selections, `mass`, `center`, `inertia`, `bounding_box` | TET4/TET10 (curved second order), surface meshes, local `maxh` per face | active (2026-10) |
| **gmsh** | GPL-2.0-or-later; closed-source integration needs another license | 4.15.2: py3-none (any Python 3), Windows x64, Linux x64, macOS x64/arm64 | 36-42 MB | OCC kernel: STEP/IGES/BREP with labels, `getEntitiesInBoundingBox`, mass, center, inertia | tetrahedra, hexahedra, transfinite, physical groups | active (2026-03) |
| **cadquery-ocp** (OCP) | Apache-2.0 (bindings); OCCT LGPL | 8.0.1.1.0: CPython 3.11-3.14, Windows, Linux x64/arm64, macOS | 48-68 MB | full OCCT 8.0.1 API | OCCT tessellation only | active (2026-10) |
| **build123d** | Apache-2.0 | 0.14.0 (2026-12-04), Python 3.11-3.14, pure Python on OCP | small + OCP | scripted CAD, selectors by type, position, area, sort and group; `import_step`, `export_step` | tessellation only | active |
| **cadquery** | Apache-2.0 | 2.8.0 (2026-06), Python >=3.11, needs OCP <8 and nlopt, casadi, trame, numba | small + many deps | scripted CAD, string selectors (`">Z"`), STEP | tessellation only | active |
| **pythonocc-core** | LGPL-3.0 | conda-forge only (8.0.1.2, 2026-10); PyPI has 0.16 of 2014 | - | full OCCT API (SWIG) | tessellation only | active, not pip |
| **trimesh** | MIT | 5.2.2 (2026-11), pure Python, numpy only | small | no B-rep; STEP only through `cascadio` (STEP to GLB, triangles) | no volume mesh | active |
| **cascadio** | MIT | 0.1.1: CPython 3.9-3.14, Windows, Linux, macOS | 17-28 MB | STEP to GLB (tessellated, topology lost) | - | young |
| **manifold3d** | Apache-2.0 | 3.5.5: CPython 3.9-3.15, all platforms | 1-2 MB | no; robust booleans of manifold triangle meshes, face IDs kept | - | active |
| **meshio** | MIT | 5.3.5 (2024-01), pure Python | small | no; many mesh file formats | - | no release since 2024 |
| **pyvista** (VTK) | MIT (VTK BSD) | 0.49.3 (2026-11) | large (VTK) | no | via add-ons | active; a second renderer |
| **open3d** | MIT | 0.20.0: CPython 3.10-3.14; Linux x64 400 MB | 48-400 MB | no; point clouds, scans | surface reconstruction | active |
| **usd-core** (OpenUSD) | TOST-1.0 (Apache-2.0 based) | 26.11: CPython 3.11-3.14, all platforms | 13-41 MB | no STEP; USD scenes, meshes | - | active |
| **usd-brep** (NVIDIA) | Apache-2.0 | 1.0.2 (2026-11): CPython 3.12 only, Windows, Linux | - | NURBS B-rep kernel (SMLib), booleans, tessellation, USD `BrepArray`; OCCT converters | tessellation | first release 2026-10 |
| **warp-lang** (NVIDIA) | Apache-2.0 | 1.20.0: CPython 3.11-3.15 | - | no; GPU mesh queries, volumes | - | active |

Verified locally with netgen-mesher 6.2.2608 (venvP314): a box with faces named `top` and `bottom`, written by
`WriteStep`, read again by `OCCGeometry('t.step')`, keeps both names; `shape.faces['top']` and `shape.faces[Z > 2.9]`
select it; `mass`, `center`, `inertia`, `bounding_box` are exact; `GenerateMesh` gives the boundary names
`top`/`bottom` per surface element (`FaceDescriptor(index).bcname`), and `SecondOrder()` makes 10-node tetrahedra -
all without NGsolve.

**Recommendation**:
- **Primary: `netgen.occ`.** It is in use, pip-installable on the three platforms, LGPL (dynamic use from Python is
  unproblematic for Exudyn's license), small, and the only package that covers STEP, names, queries, mass properties
  and a TET10 mesher in one. Its mesh feeds both paths of FEMredesign.md: the element kernel
  (`ComputeMassAndStiffnessMatrices`) and NGsolve as a backend (L7).
- **Optional: gmsh** as a second mesher (hexahedra, structured and transfinite meshes, large assemblies). Its GPL
  license is fine for an optional import by the user, but gmsh must never be bundled or required.
- **Optional: OCP shapes** from build123d or CadQuery are accepted as input (section 5.4), for users and AI tools that
  script CAD in these libraries, whose selectors are the most expressive. Not a backend of the module.
- **Optional: trimesh** for triangle mesh formats beyond STL (OBJ, PLY, glTF, 3MF); `manifold3d` for mesh booleans
  where needed. STL stays with Exudyn's own reader in `graphics.py`.
- **Not used**: pythonocc-core (conda only), meshio (unmaintained; FEMredesign S2 parses `.msh` itself), pyvista and
  open3d (size, second renderer), cascadio (topology lost).

---

## 5. The module `exudyn.geometry`

### 5.1 Name

| name | for | against |
|---|---|---|
| **`exudyn.geometry`** | says what it is; covers B-rep and triangle meshes; no module of that name in `exudyn` | a common word: "geometry" also means the graphics and contact shapes; the docstring says "solid and B-rep geometry" |
| `exudyn.cad` | short, clear for STEP | suggests a CAD modeler; triangle meshes are not CAD |
| `exudyn.brep` | precise | too narrow for STL and meshes; a term unknown to many users |
| `exudyn.shapes` | neutral | clashes in meaning with the contact shapes (futureContactModule.md section 3) |

The package `python/exudyn/geometry/` (decision G12), imported lazily like `exudyn.FEM`; import and generation are
in the same package, as both produce the same `Geometry`:
- `__init__.py`: the public functions (`ImportSTEP`, `Geometry`, ...), which load the backend on first use;
- `geometryCore.py`: `Geometry`, the entity table, `Selection`, `Describe`/`Summary`; numpy only, no backend import;
- `netgenBackend.py`: read and write STEP, BREP, IGES with units; the checked generation functions (one angle unit,
  the crash cases of netgenOCC.md section 19 caught before they reach OCC); tessellation; mass properties; the mesh
  hand-over;
- `geometryViewer.py`: `GeometryViewer` (section 5.6);
- later, each in its own file: `gmshBackend.py`, `ocpBackend.py` (section 5.4).

`graphics` stays the render data, `surfaces` the patches of the surface markers, `FEM` the mesh.

### 5.2 Objects

- **`Geometry`**: one shape (solid, compound or assembly) of a backend, with `unit` (meters per file unit),
  `source` (file name, hash), and the entity table.
- **Entity table**: per solid, face, edge (vertices on request) a row with `kind`, `id` (stable within one
  `Geometry`, ordered by a geometric key: center, then area), `name`, `surfaceType` (plane, cylinder, cone, sphere,
  torus, bspline, other), `area`/`length`, `center`, `normal` (planes), `axis`, `radius` (cylinders, cones, circles),
  `boundingBox`, and the adjacency (faces of an edge, solids of a face). Built once, numpy arrays.
- **`Selection`**: a list of entities of one kind, the result of a query, with `Name(name)`, `Ids()`, `Axis()`,
  `Center()`, `Area()`, set operations (`|`, `&`, `-`) and `Expect(n)` (raises if the count differs).

The backend shape stays accessible (`geo.shape`), so that nothing of netgen.occ or OCP is hidden or copied.

### 5.3 API sketch

```python
import exudyn.geometry as eg

geo = eg.ImportSTEP('bracket.step', unit='mm')       #or eg.ImportBREP, eg.ImportMesh('part.stl'); SI inside
print(geo.Describe())
# Geometry 'bracket.step': 1 solid, 26 faces, 64 edges; unit mm -> m; box [0,0,0]-[0.12,0.04,0.03] m
# volume 5.81e-05 m^3; with density 7850: mass 0.456 kg, COM [0.061, 0.020, 0.012]
# named faces: 'mount' (plane, n=[0,0,-1], 2.4e-3 m^2), 'bore' (cylinder, axis [0,0,1] through [0.1,0.02,0], r=0.006)
# unnamed faces: 24 (12 plane, 8 cylinder, 4 bspline); geo.Summary() lists all
d = geo.Summary()                                     #JSON-able dict, deterministic order

#select by type, direction, position, size, name; every query is one line of the script
bores = geo.Faces(surfaceType='cylinder', axis=[0,0,1], radius=(0.005, 0.007)).Expect(2)
bores.Sorted(key='x')[0].Name('boreLeft')
bores.Sorted(key='x')[1].Name('boreRight')
geo.Faces(normal=[0,0,-1], extreme='min z').Expect(1).Name('mount')
geo.Faces(inBox=([0,0,0],[0.01,0.04,0.03])).Name('clamp')  #all faces inside the box
geo.Faces(near=[0.06, 0.02, 0.03]).Expect(1).Name('load')   #the face closest to a point
geo.Faces(name='bore*')                                     #names with wildcards

axis = geo.Faces(name='boreLeft').Axis()            #[point, direction] of the exact cylinder
mp = geo.MassProperties(density=7850)                #mass, COM, inertia at COM: exact, from the B-rep
geo.SaveSTEP('bracketNamed.step')                    #names kept for the next run

#scripted construction: the backend's own API, wrapped as a Geometry
import netgen.occ as occ
box = occ.Box((0,0,0), (0.1,0.04,0.02)) - occ.Cylinder(occ.Pnt(0.08,0.02,0), occ.Z, r=0.006, h=0.02)
geo2 = eg.Geometry(box)
geo3 = eg.FromOCP(build123dPart)                     #a build123d or CadQuery shape, via an in-memory BREP

#graphics: tessellation with the exact feature edges and colors per name
gData = geo.GraphicsData(color=graphics.color.steelblue, faceColors={'bore*': graphics.color.red},
                         deflection=1e-4, addEdges=True)
eg.RenderImage(geo, 'bracket.png')                   #raytraced, no window; for checking by people and AI tools
```

The mesh, in `exudyn.FEM`:

```python
from exudyn.FEM import FEMinterface
fem = FEMinterface()
fem.MeshFromGeometry(geo, maxh=0.004, order=2, mesher='netgen',      #'gmsh' optional
                     localSize={'bore*': 0.001})
# fills nodes, elements (TET10), and for every named entity:
#   nodeSets['boreLeft'], surfaceSets['boreLeft'] ([element, face] rows), elementSets[<solid name>]
#   metaData['geometry'] = {'source', 'unit', 'entities': {'boreLeft': {'surfaceType':'cylinder','axis':...}, ...}}
fem.ComputeMassAndStiffnessMatrices(material=steel)
interfaces = [fem.GetInterface('boreLeft'), fem.GetInterface('boreRight', fields=['stretch'])]
fem.ComputeHurtyCraigBamptonModes(interfaces=interfaces, nEigenModes=10)
```

### 5.4 Backends and their exchange

- One backend class per package (`netgen`, `gmsh`) implements: read, write, entity table, tessellate, mass
  properties, mesh. The `Geometry` holds the shape of its backend.
- **Shapes cross between bindings as BREP or STEP data**, not as C++ objects: OCP, netgen.occ and gmsh link
  different OCCT versions (8.0.1, 7.8.1, gmsh's own), so a shape object of one is not one of the other. `FromOCP`
  writes the BREP of the OCP shape into memory and reads it with netgen.occ; names go through STEP.
- Triangle meshes (STL and others) are not treated specially: they hold a surface only, their readers stay in
  `graphics`, and a closed one is meshed by netgen as a volume (`netgenSTLtest.py`); there is no segmentation into
  faces and no fit of planes and cylinders (decision G5). Netgen's STL mesher takes one closed domain; it is a mesh
  source for `exudyn.FEM` where no B-rep exists (scans, exported meshes), not a geometry of this module.
- **Other backends later.** The evaluation of netgen.occ (netgenOCC.md) shows what a second backend would add:
  - **OCP** (`cadquery-ocp`, OCCT 8 with almost the full API, Apache-2.0 bindings): surface types and parameters
    (`BRepAdaptor_Surface`), shape checks (`BRepCheck_Analyzer`), variable fillets, drafts, principal axes of
    inertia, IGES, STL and glTF writers, STEP with units, assemblies with names and colors (XCAF). It has no mesher:
    an OCP geometry goes to netgen or gmsh as BREP or STEP data. It is the backend for a user who needs more CAD
    than netgen.occ offers; 48-68 MB per wheel.
  - **gmsh**: its own OCC kernel behind a tag-based API (entities by dimension and number, no shape objects); the
    backend for hexahedra and structured meshes (G4), not for modeling.

  A switch of the backend leaves a script unchanged if it uses only the module's own functions:
  - **the backend contract**: `geometryCore.py` defines the functions every backend implements (read, write,
    entity rows with surface type and parameters, tessellation, mass properties, the generation functions, the hand-over
    to a mesher); `Geometry` calls only these, and a test runs the same checks against every installed backend;
  - **generation through the module**: `eg.Box`, `eg.Cylinder`, booleans as operators on `Geometry`, the WorkPlane
    wrapped; a script that builds with `netgen.occ` directly (`eg.Geometry(occ.Box(...))`) or uses `geo.shape` is
    bound to netgen;
  - **ids from geometry, not from the backend**: entities ordered by a geometric key (section 5.2), so that the same
    part gives the same ids in both backends; names and queries are the stable reference across backends anyway.

  What a switch to OCP still changes: the backend file is new work (the generation functions in OCP's API); the
  tessellation and the last digits of mass properties differ; meshing goes through netgen or gmsh with the names
  carried by STEP, since BREP loses them; two OCCT versions in one process are not yet checked (section 10).

### 5.5 Internal geometry functionality

Kept in numpy, without a backend: the entity table, the queries on it, the selections and `Describe`/`Summary`; the
mass properties of closed triangle meshes stay in `graphics.FromSTLfile`. Nothing of a B-rep kernel is written in
Exudyn.

### 5.6 Showing a geometry without a FEM mesh, and the geometry viewer

The renderer needs triangles, but not a FEM mesh: the tessellation of OCC (BRepMesh, netgenOCC.md section 17) takes
milliseconds, follows the curvature by a deflection and an angle, and gives per triangle the face it belongs to and
per point the normal of the exact surface. With these normals in the GraphicsData a cylinder is drawn round with few
triangles; the 6-node triangles of `graphics` (`triangles6`) are not needed for the look. STL loses the normals and
the faces, which is why the STL files of the evaluation look faceted.

**`exudyn.geometry.GeometryViewer`**, a Python tool in the style of `AnimateModes`, which shows one or several
`Geometry` objects in a temporary `MainSystem` and returns when the window closes:
- one ground object per part, or per face on request, with the tessellation as its graphics and the feature edges as
  lines; selection by mouse then gives the part or face (the renderer selects items);
- a list of the parts or faces with name, type and size, and per row: show, hide, transparent, color; text labels
  with the names;
- an explosion view: each part shifted from the common center by a factor;
- `RenderImage(geometries, fileName)` without a window, for checks by people and AI tools.
Selections made in the viewer are printed as the query line of the script (G11: the names stay in the script or in
STEP, the viewer gives no side file).

### 5.7 Saving a geometry, and the formats of tessellations and meshes

A netgen.occ shape cannot be pickled. It is saved in one of the two formats of OCC, both exact (checked with a box
minus a cylinder: the same volume to the last digit and the same order of the faces after reading):

| | STEP | BREP |
|---|---|---|
| content | B-rep, names of faces, edges and solids, colors, assemblies | B-rep only, the native text of OCC |
| names and colors | kept | lost |
| unit | always written in mm; `SaveSTEP` scales from m and states the unit | the numbers as they are (m) |
| other programs | every CAD system | OCC-based programs only |
| size | 19 kB (the example) | 3.6 kB |

- **`geo.SaveSTEP(fileName)`** is how a geometry is saved: exact, with its names (G11), readable by any CAD system.
- **`geo.ToDict()`** gives the geometry inside other data of Exudyn (`FEMinterface.SaveToFile`, a model saved to
  `.h5` or `.json`): the BREP text, the unit, and per entity id its name, color and mesh size; `eg.FromDict(d)`
  restores it. This works because BREP keeps the order of the entities. It is the one place where names are stored
  beside STEP, as part of the same dict, not as a side file.
- dict, JSON or h5 of the triangles are not a geometry: they are a GraphicsData (below), from which the exact surface
  cannot be recovered.

| content | format | why |
|---|---|---|
| the geometry | STEP (names, colors; AP242), BREP inside a run | exact; the tessellation is derived from it in milliseconds and is not stored |
| a tessellation for Exudyn alone | the GraphicsData as it is (the `.h5`/dict of `graphics`) | no new format |
| a FEM mesh with named sets | gmsh `.msh` 4.1 | second-order elements (TRIA6, TET10, HEX20/27), physical groups as named sets, read and written by many programs; the parser is planned in FEMredesign S2 |
| a FEM result for ParaView | VTK `.vtu` | quadratic cells, point and cell data; an export, not an input |

STL stays the input of triangle meshes (G5) and an export for 3D printing; it holds no normals per point, no names
and no curved elements. A glTF export is not planned (maintainer 2026-12-19: the GraphicsData is enough).

### 5.8 Formats that cannot be read

- **IGES**: read by netgen.occ (`OCCGeometry('part.igs')`); without names of faces and with more healing problems
  than STEP; accepted, STEP preferred.
- **Native CAD files** (SolidWorks `.sldprt`/`.sldasm`, Parasolid `.x_t`, CATIA, NX, Inventor, Creo): proprietary;
  readers exist only commercially (HOOPS Exchange, CAD Exchanger, the OCCT commercial converters). The user exports
  STEP AP214/AP242 from the CAD system, which keeps the names of faces and parts where the exporter writes them.

### 5.9 Test files

- Generated by scripts with netgen.occ: the 14 scripts of the evaluation (netgenOCC.md), parts with names written to
  STEP and read again; no download needed, the basis of the test models.
- In the untracked `tmp/stepSamples` (maintainer, from GrabCAD: excavators, a gearbox, a wind turbine, an engine;
  0.1-61 MB) and `tmp/stepTestSet` (downloaded 2026-12-19: the 33 STEP files of the NIST MBE PMI test cases,
  AP203 and AP242, from https://www.nist.gov/document/nist-pmi-step-files; two STEP and five BREP samples of the OCCT
  repository, `data/step` and `data/occ`). None of them goes into the repository; a test model uses generated parts
  or a small NIST file after its license is checked (public domain, acknowledgement asked).
- Further public STEP files from real CAD systems, for the import of names, units and assemblies:
  - NIST CAD models and the MBE PMI test cases (public domain; AP203/AP242 from several CAD systems);
  - the test data of OCCT and FreeCAD (LGPL);
  - the ABC dataset (about one million Onshape models as STEP, research use) and the Fusion 360 Gallery dataset,
    for checks at scale outside the repository;
  - GrabCAD, by hand, where a specific part is needed (license per model; not for the repository).

### 5.10 FEM interfaces, ties and joints chosen on the geometry (evaluation 2026-12-19)

The maintainer asked (2026-12-19) whether the geometry viewer could define the faces of FEM interfaces: assign
names, choose the interface condition (RBE2, RBE3, FlexibleIE) or a tied contact, with the adjacent faces found
automatically, possibly by a second tool after meshing.

**What exists.** On the geometry side the names of faces, which netgen carries into the boundary names of its mesh
(`CreateNGsolveBoundaryNodeSets`, and the planned `MeshFromGeometry` with `nodeSets` and `surfaceSets` by name,
sections 5.3 and 7); the entity table with type, normal, axis, radius and box of every face; the solids named by
their part (`Parts`). On the FEM side `AddNodeSet`/`AddSurfaceSet`, `GetInterface(nodeList, weights, fields)`, the
interface dicts with `'type'` RBE2, RBE3, FlexibleIE or PolynomialIE (FEMmodes.md), `TieSurfaces(slave, master)`,
`Merge`, `GetSolidSurfacePatches` (the surface of a mesh in patches by a feature angle) and
`GetSurfaceFaceColors`. In the renderer a click selects an item and `renderer.GetState()` carries its number
(`mouseSelectionItemID`); the viewer with `parts='faces'` has one ground object per face, so a click gives a face id.

**Evaluation.**
- **The geometry is the place to choose**: a face is one entity before meshing and hundreds of element faces after
  it; a name on the geometry survives a finer mesh, a selection of element faces does not. So names and roles are
  chosen in the geometry viewer; the tool after meshing checks them and serves meshes that come without a geometry
  (Abaqus, gmsh, NGsolve).
- **The result is script text** (G11): the dialog prints the query of each picked face with its name
  (`geo.Faces(surfaceType='cylinder', radius=0.006, near=[0.08, 0.02, 0.01]).Expect(1).Name('boreLeft')`, the name
  query where the face has a name from CAD) and the dict of the roles; the user pastes them into the script, where
  they are rerun on a changed geometry, reviewed and written by AI tools. No state stays in the viewer.
- **Roles are not geometry attributes**: the name belongs to the face (and goes to STEP and `ToDict`); the role -
  RBE2, RBE3, FlexibleIE, fixed, a load, a tie partner, a joint - is a dict that FEM reads
  (`{'boreLeft': {'type': 'RBE3'}, 'flange': {'type': 'RBE2'}}`), so that `exudyn.geometry` does not import FEM.
- **Adjacent faces are found on the geometry, exactly and cheaply**: from the entity table, the pairs of faces of
  different solids whose boxes overlap within a tolerance, and then by type: planes with opposite normals in the same
  plane; coaxial cylinders, cones and spheres with equal radii (a shaft in a bore, a press fit) or with a clearance
  (a bearing seat); other types by the distance of the backend (`BRepExtrema`, in netgen.occ `Distance`) of the
  candidate pairs. Sorted boxes make it O(n log n): 9720 faces of the gearbox are a matter of seconds. Each pair gets
  its kind, its gap and a suggested coupling: a **tie** (bonded parts of one flexible body), a **joint** (a cylinder
  pair with clearance: revolute; a plane pair: planar or prismatic), or an **interface pair** (two reduced bodies
  coupled by RBE3 or FlexibleIE on both sides with the same frame).
- **Bonded parts, two ways**: `Glue` of the backend makes the touching faces shared, so the mesh is conforming and no
  tie is needed (one body); or separate meshes with `TieSurfaces` between the named faces of a pair, when the parts
  have different materials or mesh sizes.
- **After meshing, a second tool on the FEMinterface**: the surface and node sets drawn in colors by name, the
  interface frames (the exact axis from `metaData['geometry']`, or the fitted one), the ties with their unmatched
  nodes; for a mesh without geometry the same pair search on the patches of `GetSolidSurfacePatches` proposes the
  ties between element sets. It reuses `GeometryScene` and its dialog with mesh patches as parts.

**Workflow** (the lines marked `*` do not exist yet; `ContactPairs`, the picking in the viewer and `FaceRoles` exist
since RG30.7 and RG30.8, section 12.5):

```python
geo = eg.ImportSTEP('gearbox.step')                        #parts with names, solids named by part
pairs = geo.ContactPairs(clearance=0.0002)                 #adjacent faces of different solids, kind, gap, suggestion
eg.GeometryViewer(geo, parts='faces', pairs=pairs)         #double click a face -> name, role; pairs -> tie/joint/...
#the dialog prints, to be pasted into the script:
geo.Faces(surfaceType='cylinder', radius=0.006, near=[0.08, 0.02, 0.01]).Expect(1).Name('boreLeft')
femRoles = {'boreLeft': {'type': 'RBE3'}, 'flange': {'type': 'RBE2'},
            'tie1': {'type': 'tie', 'faces': ('hubBore', 'shaftSeat'), 'kind': 'cylindrical', 'gap': 0.0}}
fem = FEMinterface()
fem.MeshFromGeometry(geo, maxh=0.004)                      #*: nodeSets/surfaceSets by name (G8, after FEM L5)
interfaces = [fem.GetInterface(name, type=r['type']) for (name, r) in femRoles.items() if 'type' in r]   #*: by name
fem.TieSurfaces('hubBore', 'shaftSeat')
FEMviewer(fem)                                             #*: the check after meshing
```

Planned (maintainer 2026-12-19): `ContactPairs` with a test on generated assemblies as RG30.7; picking in the viewer
with the printed lines and the pairs as RG30.8; the FEM side - `MeshFromGeometry`, `GetInterface(name)` and the
viewer of a mesh - after FEMredesign L5 (G8).

### 5.11 The revised viewer: parts with their faces, body types and a model description (proposal 2026-12-20)

The maintainer tried `GeometryViewer` with `geometryFacePicking.py` (2026-12-20): the double click works, but the
interface is not self-explanatory, and the faces of the four parts in one flat list do not show what belongs
together. Requested: a help button, the faces grouped by part with show, transparent and color per part, the explosion
per part, the couplings per part, a body type per part (rigid, reduced FFRF, nonlinear FEM; their options later), a
selection of several parts with one dialog to assign body type, color and transparency, and the result as a data
structure that is printed and saved to a file. The dialog changes reached the render window only at the next zoom
(fixed: `GeometryScene.Update` sends the redraw signal), and 9 colors were too few (now 26 named colors).

**The tool**, `GeometryViewer(geo, pairs=..., description=None)`:
- **One table as a tree**: a row per part (the solids of a part of the STEP structure, or a solid), its faces as
  child rows, collapsed by default. Show, transparent and color on a part row act on all its faces; on a face row,
  on that face. The double click in the render window opens the part and selects the face row.
- **Columns of a part row**: show, transparent, color, body type (rigid, ground, ffrf, fem; '-' for a part tied into
  another body, which takes the body type of that body), material (the standard materials of exudyn.materials and
  those added in the subdialog 'materials...'; the options of a flexible part in the subdialog 'options...'). Face rows: show, transparent, color,
  name, role (as now).
- **Several rows selected** (CTRL, SHIFT, a rubber band in the table): the button 'assign...' opens a small dialog
  for body type, color, transparency, material of all of them.
- **Explosion**: 'by part' (default) or 'by face', one switch.
- **Couplings by part pair**: the contact pairs grouped by the two parts, one row per part pair ('shaft - hub:
  2 cylindrical, tie'), the coupling chosen there acts on its face pairs, which are child rows that may be set one by
  one. A part pair row shows the bodies that result ('shaft+hub', joints), updated with each change - the
  `CreateMultibodyModel` grouping runs in milliseconds without the tessellation.
- **The help button '?'**: a short text of what the rows, columns, clicks and keys do. The same button, with one
  helper in `exudyn.misc.GUI`, in the SolutionViewer, the visualization settings dialog and AnimateModes.
- **Load, save, print**: 'save' writes the model description to a JSON file, 'load' continues one, 'print' prints
  the lines of the script.

**The model description**, a dict and its JSON file (revises G11, which allowed no side file; the queries keep the
names valid for a changed CAD file, as the script does):

```
{'format': 'exudyn.geometry.ModelDescription 1', 'geometry': {'file': 'engine.step', 'unit': 0.001, 'hash': ...},
 'parts':  [{'name': 'crank', 'query': "geo.Solids(name='Part9*')", 'bodyType': 'rigid',
             'material': 'Aluminium', 'color': 'steel blue', 'alpha': 1., 'show': True,
             'options': {}}],                   #ffrf: nModes, reduction type ('HCB', 'eigen'), ...; fem: element type
 'faces':  {'boreLeft': {'query': "geo.Faces(surfaceType='cylinder', radius=0.006, near=[...]).Expect(1)",
                         'role': 'RBE3'}},
 'pairs':  [{'parts': ['crank', 'conrod'], 'faces': ['crankPin', 'conrodBore'], 'kind': 'cylindrical',
             'gap': 0.005, 'suggested': 'contact', 'coupling': 'revolute'}],
 'view':   {'explode': 0.3, 'explodeBy': 'part'}}
```

- `ModelDescription.FromGeometry(geo, pairs)`, `.Save(file)`, `.Load(file, geo)` - the queries run on the geometry
  and fail with their `Expect` when the CAD file changed so much that a part or face is not found again.
- `CreateMultibodyModel(mbs, geo, description=...)` builds from it: ground and densities from the parts, the
  couplings from the pairs; 'ffrf' and 'fem' bodies after `MeshFromGeometry` (G8): until then they are refused with
  a clear message (G15).
- The script stays the primary record (G11): `description.Script()` gives the lines that make the same model, for the
  user who prefers the script or an AI tool.

**Trying it**: `tmp/geometryModels` (untracked) has a prototype of the workflow with the existing functions - import,
the viewer, the description written to and read from JSON, edited by hand, the model built - on five assemblies: the
machine of geometryFacePicking.py, the generated two-stage gearbox of RG1.16.8, OneStrokeEngine, CAT excavator and
Jez_gearbox (GrabCAD files, not for the repository).

**The steps** (RG30.13-RG30.16):
1. **RG30.13 Qt and the help button '?'**: the compatibility module, the dialog on Qt; the help button in the GeometryViewer, the SolutionViewer, the visualization settings dialog and
   AnimateModes: one helper in `misc/GUI.py`, a text per dialog. S.
2. **RG30.14 The parts with their faces as a tree**, show, transparent and color per part, explosion by part or face,
   several rows selected and 'assign...', the couplings by part pair. M.
3. **RG30.15 The model description**: the dict and JSON, save and load in the viewer, the body types in the table,
   `CreateMultibodyModel(description=...)`, a test model with a description file, geometryFacePicking.py with parts.
   M.
4. **RG30.16 The body types ffrf and fem** from the description: the parts meshed by netgen and reduced (FFRF) or kept
   as ObjectSolidFEM, interfaces at the joints; after the FEM side of G8. L.

**Decided by the maintainer** (2026-12-20): the four steps RG30.13-RG30.16 as proposed; G14 yes (the JSON file
beside the script, with queries); G15 yes (refused until RG30.16). The dialog is built on Qt (G16).

- **G16 - the dialog on Qt.** The GeometryViewer is an editor of a tree and tables, which tkinter does badly
  (no checkboxes or editors in the cells of `ttk.Treeview`, no undo, no layout that keeps its panels). Its dialog is
  built on Qt through `exudyn.misc.qtCompat`, which takes the binding already imported in the process (so that it
  never loads a second one next to matplotlib or Spyder), else the one named by the environment variable `QT_API`,
  else PySide6, PyQt6 or PyQt5, and smooths their differences for the classes used. Qt is an optional dependency;
  the geometry, the model description and `CreateMultibodyModel` work without it. The other dialogs stay on tkinter
  until the Qt dialog has proven itself.

---

## 6. The data flow

```
STEP, BREP ----\                             +--> FEM.MeshFromGeometry --> FEMinterface: nodes, elements,
scripted shape --> Geometry (backend shape   |      (netgen | gmsh)         nodeSets, elementSets, surfaceSets,
(netgen.occ,  |    + entity table + names) --+                              metaData['geometry']
 OCP)         |                              |                                |
STL, OBJ, ... /                              |                                +--> GetInterface(name) --> HCB, S5 modes
                                             |                                +--> ObjectSolidFEM: fixed nodes,
                                             |                                |    pressure faces, convection faces
                                             |                                +--> TieSurfaces, contact surfaces
                                             +--> MassProperties --> mbs.CreateRigidBody(inertia=...)
                                             +--> Axis(), Center() --> joints (CreateRevoluteJoint axis, position)
                                             +--> GraphicsData --> graphicsDataList of bodies; ExportSTL
                                             +--> PlanePatch/CylinderPatch --> surface markers (exudyn.surfaces)
                                             +--> triangles, convex hulls, primitives --> contact (GeneralContact,
                                                  the future contact module)
```

- **Rigid bodies**: the exact inertia replaces `FromSTLfile(density=...)` for STEP parts.
- **Joints**: the axis of a named cylindrical face is the joint axis; the center of a named planar face its position.
- **Surface markers**: a planar or cylindrical face maps one to one to `surfaces.PlanePatch`/`CylinderPatch`; a
  B-spline face to Bezier patches is research.
- **Contact**: a face recognized as sphere, cylinder or plane gives an analytic contact shape; others give triangles
  (futureContactModule.md section 3), tessellated with a tolerance, not the FEM mesh.
- **Assemblies**: the parts of a STEP assembly with their placements and names; one rigid or flexible body per part,
  as the URDF import does per link (decision G7).

---

## 7. Couplings to FEMredesign.md

What FEMredesign.md must keep open or change before it is finalized:

| FEMredesign | coupling | needed |
|---|---|---|
| 1.2 the seam | a new mesh source `MeshFromGeometry` | the seam table gets the row; the sets are filled by name like those of Abaqus and gmsh |
| L5 `surfaceSets`, sets by name, `metaData` | named faces become `nodeSets` **and** `surfaceSets` with the same name; named solids `elementSets` with a material per set | sets keyed by unique names, `[element, face]` rows; a `metaData['geometry']` slot (source, unit, entity type, axis, radius) saved with `SaveToFile`; set operations as in L5 |
| L1, P2 interface dicts | an interface from a named surface set | `GetInterface` accepts a set name besides a node list; weights from the surface set's faces; an optional exact frame (cylinder axis) from `metaData['geometry']` instead of the fitted one |
| L2 node selection | the geometric queries repeat the `GetNodesIn...` functions | L2 stays for meshes without geometry; the query names alike (`inBox`, `GetNodesInBox`); examples select by name where a geometry exists |
| L7 NGsolve backend | `MeshFromGeometry(mesher='netgen')` gives a netgen mesh without NGsolve | the netgen mesh is kept privately, so that `backend='ngsolve'` builds its forms from the same mesh; `ImportMeshFromNGsolve` also fills `surfaceSets` from the boundary names |
| S1, S2 importers | Abaqus `*Surface`, gmsh physical groups: the same named sets | one set structure for all sources; the gmsh mesher of `MeshFromGeometry` writes or reads `.msh` through S2's parser |
| D7 of femPackage.md | gmsh as an optional mesher | D7 says "no dependency for the importers"; it stays for the file parsers, and is extended by: optional meshers imported at the point of use (G4) |
| S4 merged meshes and ties | glued solids (shared faces, conforming mesh) or separate parts | `Glue` in the geometry gives a conforming mesh; separate named parts go to `Merge`/`TieSurfaces` with the names of the contact faces |
| S6 mesh tools | hexahedra, structured meshes, units | hexahedra through gmsh when `ObjectSolidHexahedron` exists; units converted in the geometry, so `ScaleGeometry` is for meshes only |
| `ObjectSolidFEM`, the heat equation | pressure faces, convection faces, fixed nodes | taken from the named surface and node sets |
| TET10 | curved second-order nodes on the exact surface | the element kernel and the stress modes accept curved TET10; FEMredesign 1.2 rule 3 (equal results of the paths for straight edges) holds only for straight edges |
| 1.4 conventions | names of new functions | `MeshFromGeometry`, `GetInterface(name)`; `verbose` only; errors `"FEMinterface.MeshFromGeometry: ..."` |

The tiers R and N are not coupled beyond the element sets with materials.

---

## 8. NVIDIA, Omniverse and OpenUSD

| what | usable from a pip-installed Python package | assessment |
|---|---|---|
| **Omniverse CAD converter** (`omni.kit.converter.cad`, `omni.kit.converter.hoops`, `hoops_core`): STEP, IGES, CATIA, SolidWorks, NX, JT to USD; uses Tech Soft 3D's HOOPS Exchange, licensed by NVIDIA | no: Kit extensions, run inside Omniverse Kit apps; redistribution under NVIDIA's license terms (the documentation of the versions differs) | not usable for Exudyn; a user with Omniverse can convert to USD or STEP outside Exudyn |
| **OpenUSD** (`usd-core`) | yes, all platforms, Python 3.11-3.14 | a scene format (meshes, transforms, animation), not B-rep; useful later to **export** an Exudyn scene and animation to Omniverse, Blender or Isaac; not for import of CAD |
| **USD BRep** (`usd-brep`, SMLib kernel, Apache-2.0, first public release October 2026) | partly: wheels for CPython 3.12 only, Windows and Linux; bundles OpenUSD 25.11 and must not share a process with `usd-core` 25.11 | an exact NURBS B-rep in Python with booleans and tessellation and OCCT converters; promising for AI work on exact geometry, too young and too narrow in Python versions now; watched (G9) |
| **OpenUSD Exchange SDK** (`usd-exchange`) | yes | writing USD from own data; only with a USD export |
| **Warp** (`warp-lang`) | yes, Python 3.11-3.15 | GPU mesh queries, volumes; belongs to the GPU contact work (cudaRoadmap.md), not to import |
| neural B-rep research (UV-Net, BRepNet, BrepGen and others, mostly Autodesk and academia; NVIDIA's contribution is USD BRep) | research code | the entity table with surface types, adjacency and names is the representation these methods use; the module stays compatible by keeping it explicit |

---

## 9. Decisions of the maintainer (2026-12-05, 2026-12-19)

Planned as the group RG30 of revision1.15 (section 12).

| # | question | decision |
|---|---|---|
| G1 | name of the module | `exudyn.geometry` (section 5.1) |
| G2 | primary backend | `netgen.occ` first; the methods of `Geometry` as independent of the backend as possible (G3) |
| G3 | a `Geometry` wrapper with an entity table, or the backend shapes directly | the wrapper: names, stable ids, `Describe` and errors are Exudyn's; the backend shape stays reachable as `geo.shape` |
| G4 | gmsh as an optional mesher; FEM D7 extended to optional meshers at the point of use | yes, together with FEM; never bundled (GPL) |
| G5 | triangle meshes (STL) | not treated specially: a surface only; the STL readers and the mass properties stay in `graphics`; no segmentation into faces |
| G6 | OCP shapes (build123d, CadQuery) as input | `FromOCP` through an in-memory BREP; OCP not a dependency |
| G7 | STEP assemblies to multibody models (one body per part, joints from named faces) | yes; RG30.10 (2026-12-19): one body per group of tied parts, joints from the contact pairs |
| G8 | the order of the two notes | the sets and `metaData['geometry']` of L5 and `GetInterface(name)` fixed in FEMredesign.md before L5 and L1 are built; `MeshFromGeometry` after L5 |
| G9 | NVIDIA USD BRep and OpenUSD | not planned, no dependency now |
| G10 | where the tessellation for the renderer lives | `geo.GraphicsData()` in the geometry module, calling `graphics.FromPointsAndTrigs`; `graphics` does not import the geometry module; if the two would depend on each other, a third helper module in `misc` takes the shared part |
| G11 | the persistent names | in the script (queries) and in STEP (`SaveSTEP`); no side file of names |
| G12 (2026-12-19) | one module or a package; import and generation together or apart | a package `exudyn.geometry` with `geometryCore.py` (numpy only) and one file per backend (`netgenBackend.py` first); import and generation in the same package (section 5.1) |
| G13 (2026-12-19) | further dependencies | an optional package for a special feature is fine (netgen, gmsh, OCP, ...), imported at the point of use with an error that names the pip command; numpy stays the only mandatory one |

---

## 10. Risks

- **Python versions**: the OCCT-based wheels (netgen-mesher, cadquery-ocp, build123d) stop at 3.14 today, while Exudyn
  supports 3.15; the module is usable on 3.15 only with gmsh or for triangle meshes until they follow. Tests skip.
- **Two OCCT versions in one process** (netgen-occt 7.8.1, OCP with 8.0.1): not checked whether both import side by
  side on all platforms. The BREP exchange avoids passing objects, not loading both libraries.
- **Topological naming**: face ids change after booleans, healing or a new backend version. Mitigation: ids only
  within one `Geometry`, names and queries across runs, `Expect(n)` in scripts.
- **STEP names**: names of the CAD system arrive only where the exporter writes them (product and face labels in
  AP214/AP242); netgen reads face names, the behavior for other entity names is to be tested per CAD system.
- **Units**: OCCT converts to millimeters by default; the unit must be read or given and stated in `Describe`.
- **Mesh quality** of thin walls and small fillets: local sizes by name (`localSize`), and the FEM mesh checks of S6.
- **Licenses**: LGPL (netgen, OCCT) and GPL (gmsh) are used, not bundled; Exudyn's license is unaffected as long as no
  wheel of Exudyn contains them.
- **Size of the module**: a thin layer; anything the backend does is called, not re-implemented (CLAUDE.md rule 11).

---

## 11. Sources (checked 2026-12-05)

- netgen-mesher on PyPI: https://pypi.org/project/netgen-mesher/ (6.2.2608, LGPL-2.1, wheels 3.10-3.14), its
  dependency `netgen-occt==7.8.1`: https://pypi.org/pypi/netgen-mesher/json; the API checked locally (venvP314).
- netgen.occ tutorial: https://docu.ngsolve.org/latest/i-tutorials/unit-4.4-occ/occ.html; STEP names:
  https://forum.ngsolve.org/t/import-step-files-map-named-surface-to-boundary-condition-definition/1464
- gmsh: https://pypi.org/project/gmsh/ (4.15.2, GPL-2.0-or-later), https://gmsh.info/doc/texinfo/gmsh.html
- cadquery-ocp: https://pypi.org/project/cadquery-ocp/ (8.0.1.1.0, Apache-2.0)
- build123d: https://pypi.org/project/build123d/ (0.14.0); cadquery: https://pypi.org/pypi/cadquery/json (2.8.0)
- pythonocc-core: https://github.com/tpaviot/pythonocc-core (8.0.1.2, conda-forge), https://pypi.org/project/pythonocc-core/
- trimesh: https://pypi.org/project/trimesh/ (5.2.2); cascadio: https://pypi.org/project/cascadio/ (0.1.1)
- manifold3d: https://pypi.org/project/manifold3d/ (3.5.5); meshio: https://pypi.org/project/meshio/ (5.3.5, 2024-01)
- pyvista: https://pypi.org/project/pyvista/ (0.49.3); open3d: https://pypi.org/project/open3d/ (0.20.0)
- usd-core: https://pypi.org/project/usd-core/ (26.11); warp-lang: https://pypi.org/project/warp-lang/ (1.20.0)
- USD BRep: https://github.com/NVIDIA-Omniverse/usd-brep, https://pypi.org/project/usd-brep/ (1.0.2),
  https://develop3d.com/cad/nvidia-launches-usd-brep-geometry-kernel-for-solid-modelling/
- Omniverse converters: https://docs.omniverse.nvidia.com/kit/docs/omni.kit.converter.hoops/latest/Overview.html,
  https://docs.omniverse.nvidia.com/kit/docs/omni.kit.converter.cad/latest/Overview.html,
  https://developer.nvidia.com/blog/building-cad-to-usd-workflows-with-nvidia-omniverse
- B-rep data for learning: Better STEP, https://arxiv.org/html/2506.05417v1

---

## 12. The evaluation of netgen.occ and the proposed steps of RG30

### 12.1 What the evaluation (RG30.1) gives the design

[netgenOCC.md](../internals/netgenOCC.md) is the reference of netgen.occ by feature, every statement checked by running it; the
14 scripts and their 226 checks are in the untracked `tmp/netgenOCC`. What it changes in this note:
- **Surface types**: netgen.occ has no function for the type and the parameters of a face; the entity table reads
  them from the `DumpJson` text of each face (netgenOCC.md section 14). This parser is the most fragile part of
  `netgenBackend.py`; it is tested against analytic shapes, and an OCP backend would replace it by
  `BRepAdaptor_Surface`.
- **Tessellation**: the private `_visualizationData`, the triangles oriented by the normals of the surface (section
  17); without it a clear error names the netgen version that has it. Its fineness (deflection, angle) is an
  argument from netgen 6.2.2608 on; before, the triangulation has a fineness of its own (3e-4 volume error on the
  link of the test model) and the arguments are ignored.
- **Guards**: five inputs crash the process (section 19: a cone with angle 0, a fillet of half an edge length, a face
  of an open wire, `Extend` of a straight edge, the tessellation of an invalid thick solid); the generation functions
  check them and raise an error instead.
- **Conventions** that the wrappers unify: angles (radians for `Cone`, degrees for `Rotate`, `Revolve`), STEP always
  in mm, duplicates in `.edges` and `.vertices`, booleans returning compounds, open polygons, file extensions
  accepted in lower case only (`.STEP` of SolidWorks is rejected).
- **Names** survive booleans, fillets, chamfers, `Glue` and STEP, but not BREP: names cross between runs and between
  bindings through STEP.

How the evaluation is kept:
- netgenOCC.md is in `docs/dev/internals` as the developer reference of the backend; the user documentation of
  `exudyn.geometry` is written from it in RG30.2 to RG30.4 and links nothing in `tmp`;
- the scripts of `tmp/netgenOCC` become test models in `python/TestModels/geometry/` where a function of the module
  covers them (skipped without netgen), and `showAll.py` becomes the first example of the viewer (RG30.4);
- `tmp/netgenOCC` stays untracked and is deleted when RG30.4 is closed.

### 12.2 The steps (in the plan since 2026-12-19)

| step | what | depends on |
|---|---|---|
| RG30.1 | the evaluation of netgen.occ (netgenOCC.md); this section; decisions G12, G13; the test set | - |
| RG30.2 | `geometryCore.py` with the backend contract and `netgenBackend.py`: `Geometry` with the entity table (surface types from `DumpJson`), `Selection` with the queries and `Expect`, `Describe`/`Summary`; `ImportSTEP`, `ImportBREP`, IGES, `SaveSTEP` with units, `ToDict`/`FromDict`; `MassProperties`; test models with generated parts | RG30.1 |
| RG30.3 | `geo.GraphicsData()`: tessellation with normals, face index, feature edges, colors by name (G10); `RenderImage` | RG30.2 |
| RG30.4 | the geometry viewer (section 5.6): parts and faces as ground objects of a temporary `MainSystem`, list with show, hide, transparent, color, labels, explosion view; `showAll.py` as its example | RG30.3 |
| RG30.5 | the checked generation functions in `netgenBackend.py` (guards of section 19, one angle unit) and the rigid body from a geometry: `MassProperties` and `GraphicsData` into `CreateRigidBody`, joint axes from named cylinders | RG30.2 |
| RG30.6 | the import of the test set (section 5.9): names, units, assemblies per CAD system; the large assemblies of `tmp/stepSamples` read, shown in the viewer, times measured | RG30.4 |
| RG30.7 | `ContactPairs`: the touching faces of different solids with kind, gap and a suggested coupling (section 5.10) | RG30.6 |
| RG30.8 | picking faces in the viewer, names and FEM roles printed as script lines (section 5.10) | RG30.7 |
| RG30.9 | the documentation for people and for AI tools: the workflows by task, short and complete examples | RG30.8 |
| RG30.10 | `CreateMultibodyModel`: rigid bodies of the tied parts, ground, joints from the pairs (G7); RG30.10.1 switches for the suggested couplings | RG30.7 |
| RG30.11 | the shapes of netgen.occ kept in millimeters, every function in meters | RG30.6 |
| RG30.12 | the dialog of the viewer: a table of faces and pairs, scaled fonts, responsive, a pick selects the row | RG30.8 |
| later | `MeshFromGeometry` (after FEMredesign L5, G8); `ocpBackend.py`, `gmshBackend.py` | - |

### 12.3 What RG30.2-RG30.5 built (2026-12-19)

- `geometryCore.py` (about 1200 lines with the docstrings): `GeometryBackend` (the contract), `Geometry`, `Selection`,
  the generation functions; `netgenBackend.py` (about 350 lines); `geometryViewer.py` (`GeometryScene`,
  `GeometryViewer`, `RenderImage`); the test model `TestModels/geometry/geometryTest.py`, the example
  `geometryViewerDemo.py`, the manual chapter `geometry.md`.
- **Parameters by evaluation, not from the text**: `face.surf` is the located surface (checked on 265 planes of an
  assembly with instance placements), so the type comes from the DumpJson text and the parameters from `D1` and
  `Value`: the normal of a plane from the two derivatives, the axis and radius of cylinders, cones, spheres and tori
  from circles through three points of the surface; exact to the last digits, also for placed parts. The trimmed
  surfaces and curves of STEP files name their basis with the keys `basisSurf` and `basisCurve`.
- **Orientation of the triangles**: by the normals of the surface per point (outward), which is independent of the
  orientation flags of the faces.
- **GraphicsData** is written as a dict directly (points, normals, colors, triangles, edges), not through
  `graphics.FromPointsAndTrigs`, which has no edges (G10 otherwise as decided).
- **Fillet and chamfer guards**: OCC crashes where roundings meet or overlap; the size is refused when it is half the
  length of an edge of a face at the selected edges, or not smaller than half the length of an edge of such a face
  that is not parallel to the selected edge; a result whose volume differs by more than a half is refused.
- **Import times** (netgen 6.2.2608, the table built once): NIST parts 0.2-0.6 s, OneStrokeEngine (12 solids, 545
  faces) 4.6 s, Jez_gearbox (276 solids, 9720 faces) 45 s, ACE Excavator (114 solids, 18076 faces) 135 s. The table
  is the cost of the large assemblies (a DumpJson text per face); RG30.6 measures and reduces it.


### 12.4 What RG30.6 found (2026-12-19)

- **Product structure**: the leaves of `GetAssemblyTree` give the placed solids and the STEP instance ids, the product
  names come from the STEP text (`_StepFileInfo` in geometryCore.py, independent of the backend: instance ->
  product definition -> formation -> `PRODUCT`, with the `\X2\` encodings of non-ASCII names). `Geometry.Parts()`
  lists per placed part the product name, the instance (the name of the instance, or the product with a counter as
  in SolidWorks), the assemblies above it, its solids and its placement (rotation, position); the unnamed solids get
  the name of their part. `Describe` names the CAD system of the file. Parts survive `ToDict`/`FromDict`; an
  operation on the geometry drops them.
- **What the CAD systems write** (netgenOCC.md section 16): SolidWorks and Autodesk Fusion name products and
  instances, no faces; CATIA and NX (the NIST files) name faces and edges (`PartBody`, `Fill.1`, numbers) and have one
  product with construction shells and wires as further leaves (no parts: leaves without solids are skipped); colors
  come from Autodesk and the NIST files. The units of all files were converted by OCC (millimeters in the geometry
  context; inch appears only in PMI units).
- **Import times now** (netgen 6.2.2608; `Properties()` instead of `mass` and `center`, one integration):
  OneStrokeEngine 2.8 s (was 4.6), ACE Excavator 94 s (was 135), Jez_gearbox 43 s, of which 18.5 s are the reader of
  OCC, 7 s the solid volumes and 7 s the face areas (GProp), 6 s the DumpJson texts of 23577 edges. The wind turbine
  (61 MB, 204632 faces, 613824 edges) takes 43-52 minutes in the reader of OCC and about 2 minutes for the table
  (0.07 ms per face for `Properties`, 0.05 ms for the DumpJson text): only a faster reader would help there.
- **Tessellation in millimeters**: BRepMesh fails on a trimmed cone of the gearbox in meters at any fineness, and
  netgen.occ then crashes; the same face in millimeters works, so `Tessellate` runs on a copy scaled by 1000. OCC's
  absolute tolerances are made for millimeters: whether the backend should keep all its shapes in millimeters and
  convert at the contract (booleans and fillets of small parts in meters) was decided by the maintainer: yes, RG30.11
  (section 12.6).
- **Viewer of assemblies**: `parts='parts'`, a ground object per placed part; the angle of the tessellation is 0.5
  above 2000 faces (the gearbox with 0.15: 2.2 million triangles in 120 s; with 0.5: 350000 in 19 s).
- **Refused before reading**: STEP files with triangulated faces only (they crash the reader); a file that OCC cannot
  read raises a ValueError with the message of OCC (`Bnd_Box is void` for NIST ftc_09 e1).

### 12.5 What RG30.7 and RG30.8 built (2026-12-19)

- **`Assembly(geometries, glue=False)`**: an assembly built in a script, a part per geometry (by its name); the
  solids of the parts found by volume and center, since `Glue` makes new solids; overlapping geometries with
  `glue=True` are refused.
- **`ContactPairs(tolerance, clearance)`**: candidates by a sweep over the face boxes along x, then by type from the
  entity table; the overlap is the common face of the backend (`CommonFace`: OCC `Common` of two faces, the area and
  center of its faces), which separates faces that touch over an area from faces that meet along an edge. Planes with
  a gap are moved into one plane before `Common`; coaxial cylinders and cones overlap along the axis by the ranges of
  their edges (centers of circles, ends of lines) and by `Distance`; mixed analytic types (a plane against a
  cylinder) touch along a line and are not pairs. Times: CAT excavator 0.1 s (28 pairs), OneStrokeEngine 1.4 s (43;
  CAD systems split a cylinder into two halves, so a bore gives four pairs), Jez_gearbox 44 s (553 of 9720 faces;
  tori, mostly fillets, are pairs only when equal, as the distance of OCC to a torus takes up to 0.1 s), ACE
  Excavator 23 s.
- **`Selection.Query(variable)`**: the expression that selects an entity again: by a unique name, otherwise by type,
  normal or radius and `near`, each checked by running it; `ofSolids` where two faces of one type have the same
  center (a cone in a cup), the id as the last resort.
- **`FaceRoles`**: the model of the dialog, without a window and tested: `SetFace(face, name, role)`,
  `SetPair(k, coupling)`, `Script()` with a query and `.Name(...)` per face (unnamed faces of pairs get
  `<solid>_<id>`) and the dict `femRoles`; joints carry point and axis. `GeometryViewer(geo, parts='faces',
  pairs=pairs)` polls `renderer.GetItemSelection` (double click) and maps the object to the face; the dialog has the
  picked face (name, role, set), the pairs (use, coupling, show) and 'print script'. The dialog itself is not tested
  by the suite (no windows).

### 12.6 What RG30.10 and RG30.11 built (2026-12-19)

- **Millimeters inside (RG30.11)**: the netgen backend keeps every shape in millimeters (`lengthUnit` 0.001 of the
  backend) and converts at its functions; `Geometry(shape, unit=1.)` scales a shape built in a script, `ToDict` writes
  `lengthUnit` and `FromDict` scales a BREP text of another unit (a dict without the key is in meters). The
  tessellation needs no copy any more; ACE Excavator, whose tessellation crashed before (face 8005, in the copy in
  millimeters of a shape in meters), gives 2.6 million triangles in 330 s. The distance of OCC to B-spline faces takes
  8 times longer in millimeters (ACE Excavator 167 s against 21 s, the same pairs), so `Distance` runs on copies in
  meters (0.5 s for 3210 calls); the other functions keep their times. The test models change by 1e-13.
- **`CreateMultibodyModel` (RG30.10)**: a union-find over the solids, joined by the pairs 'tie' and 'shared', by the
  solids of one part and by the ground; a body per group (`RigidBodyParameters(solids=...)`, the mass properties of a
  compound of the solids, the graphics of their faces from the one tessellation of the geometry), densities by name;
  the pairs 'revolute' and 'spherical' between two groups give one joint per two bodies: revolute pairs on one axis
  at their mean point, spherical pairs at one point, a spherical pair on the axis of a revolute pair absorbed; other
  pairs are listed as skipped with the reason.
- **What the gearbox shows**: Jez_gearbox with `clearance=2e-4` gives 707 pairs (202 cylindrical with a gap, 153
  cylindrical touching, 329 planar touching); the bearings are drawn with equal radii, so the shafts are tied to the
  bearings and the bearings to the housing: with the housing as ground the whole gearbox is one fixed group (0
  bodies, 203 joint pairs inside it). A useful model of a CAD assembly needs the couplings decided per case - the
  switches of RG30.10.1 (#4290): a shaft longer than the bearing seat, the inner ring of a rolling bearing, screws in
  clearance holes as ties. The model takes 115 s there, mostly the tessellation.
- **The switches (RG30.10.1)**: `ContactPairs(couplings='machine')` - looseFit 0.01, shaft 'revolute', thrust
  'contact' - gives the gearbox 4 rotating shafts in the fixed housing, the model in 26 s (coarser tessellation above
  2000 faces); the rules and their limits in the manual and the log.
