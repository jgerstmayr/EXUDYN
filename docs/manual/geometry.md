(sec-geometry)=
# CAD geometry

`exudyn.geometry` holds solid geometry from CAD: parts read from STEP files or built in a script, with their solids,
faces and edges as an exact boundary representation (B-rep). A part is selected and named by queries - the
cylinders of a radius, the planes facing down, the faces in a box - and gives its exact mass properties, the axes of
its bores, and graphics with smooth curved surfaces, without a mesh. It uses the OpenCASCADE kernel of
[netgen.occ](https://pypi.org/project/netgen-mesher/), installed by `pip install netgen-mesher` (Python 3.10-3.14,
Windows, Linux, macOS) and loaded only when a geometry is read or built.

## The modules

| module | what it has |
|---|---|
| `exudyn.geometry` (geometryCore) | `Geometry` with its table of solids, faces and edges, `Selection`, the generation functions `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `ExtrudePolygon`, `RevolvePolygon`, `Assembly`, `FromDict`; the import functions `ImportSTEP`, `ImportIGES`, `ImportBREP` |
| `exudyn.geometry.geometryViewer` | `GeometryViewer`: the parts in the render window with a dialog; `RenderImage`: a raytraced image without a window; `FaceRoles`: names and FEM roles as script lines; `GeometryScene` |
| `exudyn.geometry.netgenBackend` | the backend on netgen.occ |

The functions are listed in the reference manual under the Exudyn Python modules.

## A geometry

A `Geometry` is in meters. `ImportSTEP` reads the unit of the file (OpenCASCADE gives millimeters) and converts it;
`SaveSTEP` writes millimeters, as CAD systems expect them. The names and colors of faces and solids come from the
STEP file and go back into it.

```python
import exudyn.geometry as eg
geo = eg.ImportSTEP('bracket.step')
print(geo.Describe())       #counts, box, volume, the named entities, the faces by type
d = geo.Summary()           #the same as a dict: every face with its type, area, center, normal or axis and radius
```

Built in a script, a part is a combination of the generation functions with `+` (fuse), `-` (cut) and `*`
(common), moved and rotated (angles in radians), with rounded edges:

```python
link = eg.Box([0, 0, 0], [0.2, 0.04, 0.01], name='link')
for x in [0.02, 0.18]:
    link = link - eg.Cylinder([x, 0.02, 0], [0, 0, 1], radius=0.006, height=0.01)
link = link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([0.199, -1, -1], [1, 1, 1])), 0.004)
lProfile = eg.ExtrudePolygon([[0, 0], [0.1, 0], [0.1, 0.01], [0.01, 0.01], [0.01, 0.05], [0, 0.05]], height=0.3,
                             edgeNames=['bottom', None, None, None, None, 'back'])
```

`ExtrudePolygon` and `RevolvePolygon` take the polygon and its holes in either sense of rotation. The functions
refuse what makes OpenCASCADE fail or crash, for example a fillet whose radius does not fit into a face at the edge.

## Selections and names

`Faces`, `Edges` and `Solids` return a `Selection` of the entities that fulfil all given conditions: a name (with the
wildcards `*` and `?`), a surface or curve type (`'plane'`, `'cylinder'`, `'cone'`, `'sphere'`, `'torus'`,
`'bspline'`, ... and `'line'`, `'circle'`, ...), a normal, an axis, a radius, a box, the closest to a point, the
extreme in a coordinate, the faces of solids or the edges of faces. `Expect(n)` raises an error that lists what was
found if the count differs, so that a script stops at the query when the geometry changes:

```python
bores = link.Faces(surfaceType='cylinder', axis=[0, 0, 1], radius=0.006).Expect(2)
bores.Sorted('x')[0].Name('boreLeft')
bores.Sorted('x')[1].Name('boreRight')
link.Faces(normal=[0, 0, -1]).Expect(1).Name('bottom')
point, axis = link.Faces(name='boreLeft').Axis()     #the exact axis of the bore
```

The ids of the entities are ordered by their centers, so they do not depend on the order of the file; names and
queries are the reference across changes and runs. The names stay in the script and in STEP; `ToDict` and
`FromDict` store a geometry with its names inside other data, such as a model saved to JSON or HDF5.

## Assemblies

A STEP file of an assembly gives its parts: `Parts()` lists every placed part with the name of its product, the name
of the instance, the assemblies above it, its solids and its placement in the file. The unnamed solids of a part get
the name of the part, so that `Solids(name='Gear*')` finds all instances; `Describe` lists the parts and names the
CAD system that wrote the file.

```python
gearbox = eg.ImportSTEP('gearbox.step')
for part in gearbox.Parts(name='Shaft*'):
    print(part['instance'], part['solids'].Size(), part['position'])   #volume of its solids, placement in m
```

The time to read a file grows with its faces: a few hundred faces take below a second, an assembly with 10000 faces
about 45 s, half of it in OpenCASCADE's reader; the faces are evaluated once when the file is read. A STEP file with
triangulated faces only, written for viewing, is refused, since it has no exact geometry. `GeometryViewer(gearbox,
parts='parts')` shows each placed part in its own color.

`Assembly([shaft, hub, ...])` builds an assembly in a script: the solids stay separate, each geometry is a part of its
name. With `glue=True` the touching faces are shared by both solids, so that a mesh of the assembly is conforming.

## Contact pairs and FEM roles

`ContactPairs` finds where the parts of an assembly touch: planes with opposite normals in one plane, coaxial
cylinders of equal radius overlapping along the axis, concentric spheres, coaxial cones, and other surfaces that
touch over an area. Faces that meet only along an edge are not pairs. With a `clearance`, cylinders and spheres with a
radial gap up to it are found as well - a bearing seat. Each pair has its faces and solids, the gap, the common area,
a point and an axis, and a suggested coupling: `'tie'` for touching faces (bonded), `'revolute'` for a cylinder pair
with clearance, `'spherical'` for spheres, `'shared'` for the shared faces of a glued assembly.

```python
pairs = gearbox.ContactPairs(clearance=0.0002)
print(gearbox.DescribePairs(pairs))
#pair 3: 'Shaft' - 'Bearing', cylindrical, gap 0.0002, r=0.01, at [0, 0, 0.05]; faces 9, 11 -> revolute
```

The faces of FEM interfaces, supports, loads and ties are chosen on the geometry, before meshing: a face is one entity
here, and its name becomes the name of a node and a surface set of the mesh. `GeometryViewer(geo, parts='faces',
pairs=pairs)` shows each face as a part; a double click selects a face in the render window, the dialog names it and
gives it a role (`'RBE2'`, `'RBE3'`, `'FlexibleIE'`, `'fixed'`, `'load'`), and lists the pairs with their suggested
coupling to be accepted or changed. 'print script' prints the lines for the script - a query that names each face and
the dict of the roles:

```python
geo.Faces(surfaceType='cylinder', radius=0.03, near=[0.0, 0.0, 0.01]).Expect(1).Name('hubOuter')
geo.Faces(surfaceType='cylinder', radius=0.01, near=[0.0, 0.0, 0.03]).Expect(1).Name('shaft_9')
geo.Faces(surfaceType='cylinder', radius=0.0102, near=[0.0, 0.0, 0.05]).Expect(1).Name('bearing_11')
femRoles = {
    'hubOuter': {'type': 'RBE3'},
    'revolute1': {'type': 'revolute', 'faces': ('shaft_9', 'bearing_11'), 'kind': 'cylindrical', 'gap': 0.0002,
                  'point': [0, 0, 0.05], 'axis': [0, 0, 1]},
    }
```

The script is the record: it runs again on a changed geometry and stops at a query that no longer fits. Nothing is
stored in the viewer, and the roles are not part of the geometry. `FaceRoles` gives the same lines without a window
(`SetFace`, `SetPair`, `Script`), and `Selection.Query` the query of any entity.

## Rigid bodies and graphics

```python
import exudyn as exu
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
body = mbs.CreateRigidBody(**link.RigidBodyParameters(density=7850), gravity=[0, -9.81, 0])
mbs.CreateRevoluteJoint(itemNumbers=[oGround, body], position=point, axis=axis)
```

`RigidBodyParameters` gives the center of mass as the reference position, the inertia about it, exact from the B-rep,
and the graphics in the body frame. `GraphicsData` alone gives the surface for any body or the ground: triangles from
the tessellation of OpenCASCADE with the normals of the exact surface, so that a cylinder looks round with few
triangles, the edges of the B-rep as lines, and colors by name (`faceColors={'bore*': [1, 0, 0, 1]}`).

## Checking a geometry

`GeometryViewer(geo)` shows the parts - the solids, the faces or whole geometries - in the render window of a
separate system, with a dialog: each part can be hidden, made transparent or colored, its name is written at it, and
an explosion view moves the parts apart. A click on a name prints the query of the part, to be copied into the
script. `RenderImage(geo, 'part.png')` draws the same scene with the raytracer, without a window, to check a geometry
in a script.

## Formats

STEP (AP203, AP214, AP242) is the format of exchange; IGES is read, without names. BREP, the native format of
OpenCASCADE, has neither names nor a unit. The files of CAD systems themselves (SolidWorks, Parasolid, CATIA, NX,
Creo) are exported as STEP by these systems; there is no free reader for them.
