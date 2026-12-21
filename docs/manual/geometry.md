(sec-geometry)=
# CAD geometry

`exudyn.geometry` holds solid geometry from CAD: parts read from STEP files or built in a script, with their solids,
faces and edges as an exact boundary representation (B-rep). A part is selected and named by queries - the
cylinders of a radius, the planes facing down, the faces in a box - and gives its exact mass properties, the axes of
its bores, and graphics with smooth curved surfaces, without a mesh. An assembly gives the places where its parts
touch, and from them a multibody model with bodies and joints. It uses the OpenCASCADE kernel of
[netgen.occ](https://pypi.org/project/netgen-mesher/), installed by `pip install netgen-mesher` (Python 3.10-3.14,
Windows, Linux, macOS) and loaded only when a geometry is read or built.

The chapter goes by task: importing and checking a file, building a part, naming faces, assemblies and their
contact pairs, choosing interfaces and FEM roles, rigid bodies and joints, meshing. Each task has a short example;
the complete examples are listed at the end, together with the rules for scripts, written for people and for AI
tools.

## The modules

| module | what it has |
|---|---|
| `exudyn.geometry` (geometryCore) | `Geometry` with its table of solids, faces and edges, `Selection`, the generation functions `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `ExtrudePolygon`, `RevolvePolygon`, `Assembly`, `FromDict`; the import functions `ImportSTEP`, `ImportIGES`, `ImportBREP` |
| `exudyn.geometry.multibodyModel` | `CreateMultibodyModel`: the rigid bodies and joints of an assembly |
| `exudyn.geometry.modelDescription` | `ModelDescription`: the materials and the parts of an assembly with body type, material and color, named faces with roles, the couplings by part pair; as JSON and as script lines |
| `exudyn.geometry.geometryViewer` | `GeometryViewer`: the parts in the render window with a dialog (Qt, in geometryDialog); `RenderImage`: a raytraced image without a window; `FaceRoles`: names and FEM roles as script lines; `GeometryScene` |
| `exudyn.geometry.netgenBackend` | the backend on netgen.occ |

`import exudyn.geometry as eg` gives all of them. The functions are listed in the reference manual under the Exudyn
Python modules.

## Units

Every length, point, area, volume and mass property of `exudyn.geometry` is in meters (and kg, with the density in
kg/m^3); angles are in radians. Inside, the netgen backend keeps the shapes in millimeters, the unit for which the
tolerances of OpenCASCADE and netgen are made, and converts at every function. `ImportSTEP` reads the unit of the
file; `SaveSTEP` writes millimeters, as CAD systems expect them. A netgen.occ shape built directly in a script becomes
a geometry with `Geometry(shape)` if it is in meters, or `Geometry(shape, unit=0.001)` if it is in millimeters;
`geo.shape` is the netgen.occ shape in millimeters.

## Importing and checking a STEP file

```python
import exudyn.geometry as eg
geo = eg.ImportSTEP('bracket.step')
print(geo.Describe())       #counts, unit of the file, box, volume, the parts, the named entities, the faces by type
d = geo.Summary()           #the same as a dict: every face with its type, area, center, normal or axis and radius
eg.GeometryViewer(geo)      #the parts in the render window, with a dialog of the parts and their faces
```

The names and colors of faces and solids come from the STEP file and go back into it. `Describe` is the first check
of a file: the box shows whether the unit is right, the volume whether the solids are closed, the faces by type what
there is to select. `GeometryViewer(geo)` shows the parts in the render window of a separate system, with a dialog:
a tree of the parts with their faces - a part or a single face is hidden, made transparent or colored by a click on its
cell, show and transparent of a part pass to its faces, several rows are set at once; the parts start transparent -,
with a model description (below) the body type and the material of each part, the options of a flexible part and the
materials in subdialogs, the names at the parts, an explosion view by part or by face, and a window of
the view options (transparency, edges, the tessellation, the background); a double click in the render window
selects the part and the face under the mouse, and its query is printed, to be copied into the script. The '?' button
explains the dialog. It needs a Qt binding - PySide6, PyQt6 or PyQt5 (`pip install PySide6-Essentials`); the one
already imported in the process is used, else the one named by the environment variable `QT_API`.
`RenderImage(geo, 'part.png')` draws the same scene with the raytracer, without a window.

The time to read a file grows with its faces: a few hundred faces take below a second, an assembly with 10000 faces
about 30 s, half of it in OpenCASCADE's reader; the faces are evaluated once when the file is read. A STEP file with
triangulated faces only, written for viewing, is refused, since it has no exact geometry.

## Building a part in a script

A part is a combination of the generation functions with `+` (fuse), `-` (cut) and `*` (common), moved and rotated,
with rounded edges:

```python
link = eg.Box([0, 0, 0], [0.2, 0.04, 0.01], name='link')
for x in [0.02, 0.18]:
    link = link - eg.Cylinder([x, 0.02, 0], [0, 0, 1], radius=0.006, height=0.01)
link = link.Fillet(link.Edges(direction=[0, 0, 1], inBox=([0.199, -1, -1], [1, 1, 1])), 0.004)
lProfile = eg.ExtrudePolygon([[0, 0], [0.1, 0], [0.1, 0.01], [0.01, 0.01], [0.01, 0.05], [0, 0.05]], height=0.3,
                             edgeNames=['bottom', None, None, None, None, 'back'])
link.SaveSTEP('link.step')   #for a CAD system, or to be read again
```

`ExtrudePolygon` and `RevolvePolygon` take the polygon and its holes in either sense of rotation. The functions
refuse what makes OpenCASCADE fail or crash, for example two fillets that would meet on a face (a radius of at least
half the distance of two selected edges of one face) or a fillet whose radius does not fit into a face at the edge.
A fuse makes a new solid that keeps the names of the faces but not the name of the solid: name it again with
`part.Solids().Name('part')`.

## Selecting and naming faces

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
print(link.Faces(name='bore*').Describe())           #one line per face: id, name, type, parameters, area
```

The ids of the entities are ordered by their centers, so they do not depend on the order of the file, but they
change with the geometry; names and queries are the reference across changes and runs. `Selection.Query()` gives the
query of any entity as a line of the script. The names stay in the script and in STEP; `ToDict` and `FromDict` store
a geometry with its names inside other data, such as a model saved to JSON or HDF5.

## Assemblies and contact pairs

A STEP file of an assembly gives its parts: `Parts()` lists every placed part with the name of its product, the name
of the instance, the assemblies above it, its solids and its placement in the file. The unnamed solids of a part get
the name of the part, so that `Solids(name='Gear*')` finds all instances; `Describe` lists the parts and names the
CAD system that wrote the file. `GeometryViewer(gearbox, parts='parts')` shows each placed part in its own color.

```python
gearbox = eg.ImportSTEP('gearbox.step')
for part in gearbox.Parts(name='Shaft*'):
    print(part['instance'], part['solids'].Size(), part['position'])   #volume of its solids, placement
```

`Assembly([shaft, hub, ...])` builds an assembly in a script: the solids stay separate, each geometry is a part of its
name. With `glue=True` the touching faces are shared by both solids, so that a mesh of the assembly is conforming.

`ContactPairs` finds where the parts touch: planes with opposite normals in one plane, coaxial cylinders of equal
radius overlapping along the axis, concentric spheres, coaxial cones, and other surfaces that touch over an area.
Faces that meet only along an edge are not pairs. With a `clearance`, cylinders and spheres with a radial gap up to it
are found as well - a bearing seat. Each pair has its faces and solids, the gap, the common area, a point and an
axis, and a suggested coupling: `'tie'` for touching faces (bonded), `'revolute'` for a cylinder pair with clearance,
`'spherical'` for spheres with clearance, `'contact'` for planes with a gap, `'shared'` for the shared faces of a
glued assembly.

```python
pairs = gearbox.ContactPairs(clearance=0.0002)
print(gearbox.DescribePairs(pairs))
#pair 3: 'Shaft' - 'Bearing', cylindrical, gap 0.0002, r=0.01, at [0, 0, 0.05]; faces 9, 11 -> revolute
```

The suggestion is a starting point: a CAD model often draws a rolling bearing as one solid with equal radii, which
gives `'tie'` and ties the shaft to the housing. The switches of `couplings` change the suggestions by rules:

| switch | the pairs | example |
|---|---|---|
| `'looseFit': 0.01` | cylinders with a gap of at least 0.01 times the radius become `'tie'` | a screw in a clearance hole |
| `'shaft': 'revolute'` | touching cylinders where the inner solid reaches beyond the outer face on both sides, or on one side by more than two diameters | a shaft in a bearing, a pin through a link |
| `'cylinder': 'revolute'` | all touching cylinders | |
| `'thrust': 'contact'` | touching planes normal to the axis of a revolute pair that would tie its two sides into one body | the shoulder of a shaft against its bearing |

`couplings='machine'` switches on the first, second and fourth, a preselection for machines with rotating shafts; on a
gearbox of 276 solids it gives the four shafts with their gears, nuts and washers as rotating bodies in the housing.
A hub that is held on its shaft only by friction, without a key, then rotates freely, and a screw drawn without a gap
in its holes may become a revolute pair; such a pair is changed in the script (`pairs[3]['coupling'] = 'tie'`) or in
the viewer. Bearings have a gap of 0.001 to 0.003 times the radius, clearance holes 0.05 and more.

```python
pairs = gearbox.ContactPairs(clearance=0.0002, couplings='machine')
pairs = gearbox.ContactPairs(clearance=0.0002, couplings={'shaft': 'revolute', 'thrust': 'contact'})
```

The search takes 0.1 s for an assembly of 400 faces and up to a minute for 10000 faces.

## Interfaces and FEM roles

The faces of FEM interfaces, supports, loads and ties are chosen on the geometry, before meshing: a face is one entity
here, and its name becomes the name of a node and a surface set of the mesh. In `GeometryViewer(geo, pairs=pairs)` a
double click on a face in the render window selects its row in the tree of the parts, where it is named and given a
role (`'RBE2'`, `'RBE3'`, `'FlexibleIE'`, `'fixed'`, `'load'`); the tab of the pairs lists them by part pair with
their couplings, to be changed. The viewer returns its scene; `scene.roles.Script()` gives the lines for the script -
a query that names each face and the dict of the roles
([geometryFacePicking.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/geometryFacePicking.py)):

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

The script is the record: it runs again on a changed geometry and stops at a query that no longer fits. The roles are
not part of the geometry. `FaceRoles` gives the same lines without a window (`SetFace`, `SetPair`, `Script`); the
model description below keeps them in a file.

## Rigid bodies and joints

A single part becomes a rigid body with `RigidBodyParameters`: the center of mass as the reference position, the
inertia about it, exact from the B-rep, and the graphics in the body frame. The joint takes the exact axis of a named
bore:

```python
import exudyn as exu
SC = exu.SystemContainer()
mbs = SC.AddSystem()
oGround = mbs.CreateGround()
body = mbs.CreateRigidBody(**link.RigidBodyParameters(density=7850), gravity=[0, -9.81, 0])
mbs.CreateRevoluteJoint(bodyNumbers=[oGround, body], position=point, axis=axis)
```

An assembly becomes a multibody model with `CreateMultibodyModel`: the solids tied to each other and the solids of one
part form one rigid body, the solids given as `ground` are fixed, and each pair with the coupling `'revolute'` or
`'spherical'` becomes a joint - one per two bodies, so that a shaft in two bearings gets one revolute joint. The pairs
with the coupling `'none'` connect nothing; those with other couplings (`'contact'`, ...) are listed as skipped, to be
modeled in the script.

```python
pairs = asm.ContactPairs(clearance=0.0005)
model = eg.CreateMultibodyModel(mbs, asm, density=7850, pairs=pairs, ground='base*', gravity=[0, 0, -9.81])
print(model['text'])
#multibody model of 'pendulum': 3 bodies, 3 joints, 2 solids fixed
#body 0 'arm+shaft+pin': 3 solids, mass 1.095 kg
#revolute joint ground - 'arm+shaft+pin' at [0, 0, 0], axis [1, 0, 0]; pairs 0, 3
#...
mbs.Assemble()
```

`density` is one value or a dict by the names of solids or parts (`{'bob': 2000, '*': 7850}`). The returned dict has
the object numbers of the bodies and joints, for sensors and loads; the text ends with the bodies that have no joint
and would fall freely. Above 2000 faces the curved faces are drawn coarser, as in the viewer (`angle`). A closed kinematic loop gives redundant joints,
which the model does not remove. `GraphicsData` alone gives the surface for any body or the ground: triangles from
the tessellation of OpenCASCADE with the normals of the exact surface, so that a cylinder looks round with few
triangles, the edges of the B-rep as lines, and colors by name or face id (`faceColors={'bore*': [1, 0, 0, 1], 12: [0, 0, 1, 1]}`).

## The model description

What is chosen about an assembly - which parts are fixed, which are bodies of which material, how the parts are
coupled, which faces have a name and a role - is a `ModelDescription`, edited in the viewer or in the script and
saved as a JSON file beside the script. It stores the parts and faces by queries, not by ids, and the couplings that
differ from the suggestion, by part pair; so it is read again for a changed CAD file, and stops with an error where a
part or a face is not found any more:

```python
desc = eg.ModelDescription(geo, pairOptions={'clearance': 0.0002, 'couplings': 'machine'}) #parts of 'Steel'
desc.SetPart('housing*', bodyType='ground')         #'rigid', 'ground', 'ffrf', 'fem'
desc.AddMaterial('bronze', density=8800., youngsModulus=1.1e11, poissonsRatio=0.34)
desc.SetPart('bob', material='bronze', color='red')
desc.SetPart('cover', material='Aluminium')         #a standard material
desc.SetCoupling('contact', parts=['link', 'bob'])  #all pairs of the two parts
print(desc.BodiesText())                            #the bodies and joints it gives, without building them
desc.Save('gearbox.json')                           #later: desc = eg.ModelDescription.Load('gearbox.json', geo)
model = eg.CreateMultibodyModel(mbs, geo, description=desc, gravity=[0, 0, -9.81])
```

The JSON file stores the file the geometry was read from relative to its own folder; `ModelDescription.Load('gearbox.json')`
without a geometry reads the geometry from there (STEP or IGES), so that the two files are moved together.
`GeometryViewer(geo, fileName='gearbox.json')` opens the viewer with the description of the file if it exists;
'save...' writes it, 'print' prints it with the lines of a script that make it (`desc.Script()`), and the returned
scene has it as `scene.description`. The parts are the parts of the STEP structure (`parts='parts'`) or the solids
(`parts='solids'`).

**Materials** are named: the standard materials of `exudyn.materials` (`'Steel'`, `'StainlessSteel'`, `'CastIron'`,
`'Aluminium'`, `'Titanium'`, `'Copper'`, `'Glass'`, `'Concrete'`, `'ABS'`, `'PLA'`, `'PMMA'`, `'Rubber'`, with the
values of `standardMaterialData`) are always there, and `AddMaterial` adds one by its density, Young's modulus and
Poisson's ratio, or from a `MaterialSolidBasic`; `ModelDescription(geo, material='Aluminium', materials={...})` sets
the material of all parts (default `'Steel'`) and adds the materials of the dict. A rigid part takes the density of
its material, a flexible part also its Young's modulus and Poisson's ratio. The JSON file and `desc.Script()` hold the
added materials and the material of each part that differs from the default. In the viewer the column *material*
chooses the material of a part, the panel sets it for several parts, and *materials...* lists the materials and adds
one.

The body types `'ffrf'` (a reduced flexible body) and `'fem'` (nonlinear finite elements) give
flexible bodies, below.

## Flexible bodies

A part of the body type `'ffrf'` or `'fem'` in the description becomes a flexible body of its solid, meshed by netgen
(`FEMmodel.MeshFromGeometry`, below) with the material of the part (a `MaterialSolidBasic`) and its `options`, set
in the viewer by *options...* of the body type menu of the part:

| option | default | for |
|---|---|---|
| `nModes` | 8 | `'ffrf'`: the eigenmodes beside the static modes of the interfaces; ignored by `'fem'`, so that the options stay when the body type is switched |
| `maxMeshSize` | a tenth of the diagonal of the part | the largest element size in meters |
| `order` | 2 | 1: Tet4, 2: Tet10 with the mid nodes on the exact surface |

- `'ffrf'`: a reduced body, `ObjectFFRFreducedOrder` of `mbs.CreateFFRFReducedOrderObject`, with the
  Hurty-Craig-Bampton modes of its interfaces (the free-free eigenmodes if it has none) and their stress modes, so
  that the contour shows `StressLocal` as well as `DisplacementLocal`; its frame follows the first interface.
- `'fem'`: the nonlinear finite elements of the mesh, one `ObjectSolidFEM` (`FEM.nonlinear.CreateSolidFEM`).

**The interfaces** of a flexible body are chosen on the geometry: the faces of each of its joints (the faces of the
pairs of one joint together) and the faces with a role. A joint face takes the interface type of its role
(`'RBE2'`, `'RBE3'`, `'FlexibleIE'`), else RBE3; a face of the role `'load'` is an RBE3 interface for loads and
sensors; a face of the role `'fixed'` is fixed to the ground - an RBE2 interface with a fixed joint for `'ffrf'`, its
nodes fixed for `'fem'`. Every interface has a `MarkerSuperElementRigid` (with the best-fit rotation on `'fem'`
bodies); a joint acts on the marker of its interface at the point of the joint. Two flexible or a flexible and a
rigid part touching with the coupling `'tie'` are not one body: the tie is a fixed joint (`ObjectJointGeneric`) on
the interfaces of the touching faces.

```python
desc = eg.ModelDescription(asm, pairOptions={'clearance': 0.0005})
desc.SetPart('base', bodyType='ground')
desc.SetPart('arm', bodyType='ffrf', options={'nModes': 6, 'maxMeshSize': 0.01})
desc.SetPart('link', bodyType='fem', material='Aluminium', options={'maxMeshSize': 0.01})
desc.SetFace(asm.Faces(normal=[0, 0, -1], ofSolids=asm.Solids(name='link')).Expect(1), name='tip', role='RBE3')
model = eg.CreateMultibodyModel(mbs, asm, description=desc, gravity=[0, -9.81, 0])
print(model['text'])
#multibody model of 'flexiblePendulum': 2 bodies, 2 joints, 1 solids fixed
#body 0 'link' (fem: 220 nodes; interfaces tip, link_13): 1 solid, mass 0.0378 kg
#body 1 'arm' (ffrf: 1372 nodes, 12 modes; interfaces arm_14, arm_12): 1 solid, mass 0.2445 kg
#revolute joint ground - 'arm' at [0.005, 0, 0], axis [1, 0, 0]; pairs 0
#fixed joint 'link' - 'arm' at [0.005, 0, -0.15]; pairs 1
link = next(b for b in model['bodies'] if b['name'] == 'link')
mTip = link['markers']['tip']          #for loads and sensors
```

A body of the result has its `'bodyType'`, the `FEMmodel` of its mesh (`'fem'`), its markers by the names of the
interfaces (`'markers'`; the name of a face, or of the faces of a joint joined by `+`, an unnamed face named by its
solid and id) and, for `'fem'`, the nodes of the mesh in the system (`'nodeNumbers'`). A flexible part is one solid;
its mesh is not joined to the meshes of other parts.

A rigid body and the ground have `'markers'` as well: a `MarkerBodyRigid` at the center of each named face with a
role, parallel to the global frame. A load, a drive or a sensor attached to the marker of a face name therefore stays
valid whatever body type the part gets in the viewer:

```python
markers = {name: m for body in model['bodies'] + [model['ground']] for (name, m) in body['markers'].items()}
mbs.AddLoad(LoadTorqueVector(markerNumber=markers['tip'], loadVector=[0, 0, 1], bodyFixed=False))
```

With a description, each part is drawn in its color, also in a body of several parts and in the ground, and a face in
the color set by `SetFace(..., color=...)`, also on the mesh of a flexible body until a contour replaces it.

(sec-geometry-meshing)=
## Meshing

`FEMmodel.MeshFromGeometry` meshes the solids of a geometry with netgen, without NGsolve, in meters: Tet4 or Tet10
(`order=2`, the default), the mid nodes on the exact surface. Each named face becomes a node set (with the weights of
the surface areas) and a surface set of its name, each solid an element set; `metaData['geometry']` keeps the type,
area, normal, axis and radius of the named faces, exact from the geometry. `Selection.MeshSize(maxMeshSize)` and `localMaxMeshSize`
make the mesh finer at faces:

```python
from exudyn.FEM import FEMmodel
beam.Faces(normal=[-1, 0, 0]).Expect(1).Name('clamped')
fem = FEMmodel()
fem.MeshFromGeometry(beam, maxMeshSize=0.008, order=2, localMaxMeshSize={'bore*': 0.003})
fem.ComputeMassAndStiffnessMatrices(MaterialSolidBasic(density=7850, youngsModulus=2.1e11, poissonsRatio=0.3))
interface = fem.GetInterface('clamped')                #the nodes and weights of the node set
print(fem.metaData['geometry']['entities']['clamped']) #surfaceType, area, center, normal
```

`solids` meshes a selection of the solids, `faceNames` names faces for the sets without naming them in the geometry
(as the model description does). The mesh does not depend on what was meshed or drawn before. netgen alone meshes
`geo.shape` as well, in millimeters, its boundaries named as the faces
(`OCCGeometry(geo.shape).GenerateMesh(maxh=10)`).

With the mid nodes on a curved face, a Tet10 in a thin layer - the 0.5-1 mm shoulder of a stepped shaft against
an element size of several millimeters - can be inverted at a corner. `MeshFromGeometry` checks every Tet10 by its
scaled Jacobians at the corners and the centroid, as `CheckMesh` does: the mid nodes of an inverted or degenerate
element go to the midpoints of its straight edges, the elements sharing them are checked again, and a warning
(`FEM.meshElementsStraightened`) names the solids and the number of elements; these mid nodes leave the exact surface.
An element that stays invalid with straight edges raises a `ValueError` naming the solids; a smaller `maxMeshSize`, a
`localMaxMeshSize` at the thin region or `order=1` gives a valid mesh.

## Formats

STEP (AP203, AP214, AP242) is the format of exchange; IGES is read, without names. BREP, the native format of
OpenCASCADE, has neither names nor a unit: `ImportBREP(fileName, unit=0.001)`. The files of CAD systems themselves
(SolidWorks, Parasolid, CATIA, NX, Creo) are exported as STEP by these systems; there is no free reader for them.

## Complete examples

| file | what it shows |
|---|---|
| [driveTrainFromCAD.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/demos/driveTrainFromCAD.py) | a motor, an elastic coupling, a two-stage gearbox and a brake built in the script, written to STEP and read back; the body types and faces chosen in the GeometryViewer and kept in the description `driveTrainFromCAD.json`; the coupling of finite elements, the output shaft a reduced body; the drive, the gear meshes and the brake on the markers of named faces |
| [excavatorFromCAD.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/demos/excavatorFromCAD.py) | a compact excavator - upper carriage, boom, stick, bucket with its linkage and three cylinders of barrel and rod - built in the script, written to STEP and read back; the pins in their bores become revolute joints by the description `excavatorFromCAD.json`; the closed loops of the arm completed by joints of the plane, without redundant constraints; hydraulic actuators on the markers of the pin faces in a digging cycle, a soil force on the cutting edge |
| [gearboxFlexibleFromCAD.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/demos/gearboxFlexibleFromCAD.py) | a two-stage gearbox with stepped shafts and wheels with hub, web and rim, an aluminium housing; the shafts and the wheels reduced flexible bodies of the description `gearboxFlexibleFromCAD.json`; the motor on a speed profile, the load a torque profile; the tooth forces at the pitch points bend the shafts; the twist and the bending of the output shaft against a stepped bar and beam, its bearing forces against the statics |
| [geometryAssemblyPendulum.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/geometryAssemblyPendulum.py) | an assembly built in the script (or a STEP file given as argument), its contact pairs, the multibody model, the simulation |
| [geometryViewerDemo.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/geometryViewerDemo.py) | parts built with all generation functions, described, shown in the viewer (or a STEP file given as argument) |
| [geometryFacePicking.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/Examples/geometryFacePicking.py) | the faces of a small machine picked in the viewer, named and given FEM roles, the couplings of its pairs chosen, the lines of the script printed and run |
| [geometryTest.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/geometry/geometryTest.py) | generated parts, queries, STEP and dict, tessellation, a pendulum on the axis of a named bore |
| [geometryContactPairsTest.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/geometry/geometryContactPairsTest.py) | all kinds of contact pairs, `Selection.Query` of every entity, the script of `FaceRoles` run again |
| [geometryMultibodyTest.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/geometry/geometryMultibodyTest.py) | `CreateMultibodyModel` checked against the drawing: bodies, masses, joints, densities per part |
| [geometryModelDescriptionTest.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/geometry/geometryModelDescriptionTest.py) | the model description as JSON and as script lines, the model built from it, the scene of the viewer |
| [geometryFlexibleBodiesTest.py](https://github.com/jgerstmayr/EXUDYN/blob/master/python/TestModels/geometry/geometryFlexibleBodiesTest.py) | `MeshFromGeometry` with the sets of the named faces; cantilevers of the body types `'ffrf'` and `'fem'` against the beam theory; a pendulum of a reduced and a finite element body against the rigid one |

## Rules for scripts

For people and AI tools writing a script with `exudyn.geometry`; each rule keeps the script right when the geometry
changes or comes from another file:

- **Meters and radians** at every function; the density in kg/m^3. A netgen.occ shape in millimeters becomes a
  geometry by `Geometry(shape, unit=0.001)`.
- **Check first**: `print(geo.Describe())` after the import, `print(geo.DescribePairs(pairs))` after `ContactPairs`,
  `print(model['text'])` after `CreateMultibodyModel`; read them before going on.
- **Every query ends with `Expect(n)`** when the script relies on the count: `geo.Faces(...).Expect(1).Name(...)`.
- **Names, not ids**: select by type, normal, axis, radius and `near`, name the result, and use the name afterwards;
  the ids change with the geometry. `Selection.Query()` writes the query of an entity, `Selection.QueryArgs()` the
  same as data for a file, which `Geometry.Select` runs.
- **Axes from the geometry**: joint points and axes from `Selection.Axis()` or from the pairs, not typed in.
- **Couplings are suggestions**: change `pair['coupling']` in the script where the CAD model does not show the
  function (equal radii of a bearing).
- **No windows in automated runs**: `RenderImage` instead of `GeometryViewer`, and the environment variable
  `EXUDYN_SUPPRESS_UI_WINDOW_OPEN=1`.
