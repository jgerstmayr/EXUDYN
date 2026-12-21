# netgen.occ: a reference by feature

The Python interface of OpenCASCADE (OCC) that ships with the mesh generator Netgen, the first backend of
`exudyn.geometry` (`python/exudyn/geometry/netgenBackend.py`; its design is `docs/dev/design/CADgeometry.md`).

| package | version |
|---|---|
| netgen-mesher | 6.2.2608 (`netgen.__version__`), module `netgen.libngpy._NgOCC` plus the Python file `netgen/occ.py` |
| OpenCASCADE (OCCT) | 7.8.1 (`netgen.occ.occ_version`) |
| ngsolve | installed together with netgen in the same environment |
| Python | 3.14 (environment venvP314), numpy 2.x |
| exudyn | 1.14.499 |

Every statement on this page was checked by running it. The code blocks run as they stand after
`import netgen.occ as occ; import numpy as np; from math import pi` (the file names are written to the current
folder). The 14 test scripts, the API inventory and the overview of all exported geometries are in the maintainer's
untracked folder `tmp/netgenOCC` of the repository: `apiInventory.py` (all names, signatures and docstrings, written to
`apiInventory.txt`), `01_primitives.py` ... `14_complexParts.py` (226 checks, mostly against analytic values, 85 STL
files), `occTools.py` (tessellation and STL export) and `showAll.py` (all STL files in one Exudyn scene).

## Contents

0. [Summary for exudyn.geometry](#0-summary-for-exudyngeometry)
1. [General conventions and pitfalls](#1-general-conventions-and-pitfalls)
2. [Points, vectors, axes and transformations](#2-points-vectors-axes-and-transformations)
3. [Shapes, topology and ListOfShapes](#3-shapes-topology-and-listofshapes)
4. [Primitives](#4-primitives)
5. [The WorkPlane and 2D profiles](#5-the-workplane-and-2d-profiles)
6. [Curves, wires and faces](#6-curves-wires-and-faces)
7. [Extrude, revolve and prism](#7-extrude-revolve-and-prism)
8. [Booleans and Glue](#8-booleans-and-glue)
9. [Fillets and chamfers](#9-fillets-and-chamfers)
10. [Offsets and thick solids](#10-offsets-and-thick-solids)
11. [Sweeps, lofts and helices](#11-sweeps-lofts-and-helices)
12. [Spline and Bezier surfaces](#12-spline-and-bezier-surfaces)
13. [Selections, names, colors and mesh sizes](#13-selections-names-colors-and-mesh-sizes)
14. [Surface types and parameters (the DumpJson text)](#14-surface-types-and-parameters-the-dumpjson-text)
15. [Mass properties](#15-mass-properties)
16. [STEP, BREP, units and assemblies](#16-step-brep-units-and-assemblies)
17. [Tessellation and STL export](#17-tessellation-and-stl-export)
18. [Meshing with Netgen](#18-meshing-with-netgen)
19. [Failures, crashes and what is missing from OCC](#19-failures-crashes-and-what-is-missing-from-occ)
20. [Index of the API](#20-index-of-the-api)

---

## 0. Summary for exudyn.geometry

- **Size.** 97 public names: 35 classes (33 distinct, `Axes`=`gp_Ax3` and `Axis`=`gp_Ax1`), 43 functions and 19
  constants; 180 public members of the classes (346 counting the dunder methods). The core is `TopoDS_Shape` with its
  subclasses, `ListOfShapes`, `WorkPlane` and `OCCGeometry`.
- **What works well**: primitives, the 2D `WorkPlane` with named edges, extrude/revolve, booleans with operators
  (`+ - *`), `Glue` for conforming multi-body meshes, fillets and chamfers with a constant size, offsets, pipes and
  lofts, spline curves and surfaces, exact mass properties (volume, center, inertia), STEP export and import with face
  names, colors and mesh sizes, selection of faces and edges by name, direction and position, and the Netgen mesher
  with boundary names, local mesh sizes, second order and periodic identification.
- **Names survive** booleans, transformations, fillets, chamfers, `Glue`, `UnifySameDomain`, `MakeThickSolid` and
  STEP. This is the most valuable property for the named regions of exudyn.geometry: a face named in the sketch keeps
  its name through the modeling and into the boundary names of the mesh.
- **Missing**: there is no API for the surface type or its parameters (cylinder axis and radius); they are read from
  `str(face)`, the OCC DumpJson text (section 14). There is no public tessellation with control of the deflection:
  `Triangulation()` fails with a pybind11 conversion error, `MakeTriangulation()` has no parameters, and the private
  `OCCGeometry._visualizationData(deflection, angle)` is the only usable access to BRepMesh. It does not flip the
  triangles of reversed faces (section 17). No density, no principal axes, no shape validity check, no torus, wedge,
  variable fillet or draft angle, no IGES or STL writer. The full list is in section 19.
- **Crashes**: several invalid inputs end the Python process with a segmentation fault instead of an exception
  (cone with angle 0, fillet radius equal to half the edge length, `Face` of an open wire, `Edge.Extend` of a
  straight edge, the tessellation of an invalid thick solid). An `exudyn.geometry` layer must check its arguments
  before it calls netgen.occ, and it must check the result (volume sign, finite area) after modeling operations
  that may return invalid shapes without an error.
- **Units**: STEP is always written in millimeters, with the model numbers unchanged; a model in meters must be
  scaled by 1000 before `WriteStep` and by 0.001 after reading (section 16).
- **Tessellation for graphics**: `_visualizationData` with the face orientation flip is exact, fast and gives a face
  index per triangle (useful for colors per named face); the Netgen surface mesh is the public alternative,
  correctly oriented, with isotropic triangles, but slower. Both are in section 17.
- **Structure implied for exudyn.geometry**: a thin layer that (1) creates shapes through netgen.occ with checked
  arguments and consistent units (degrees vs radians differ in netgen.occ), (2) provides the missing queries from
  the DumpJson text and from `Geom_Surface` evaluations (surface type, axis, radius, unique edges and vertices,
  face orientation), (3) tessellates and converts to `exudyn.graphics` and STL, (4) maps mass properties to
  `RigidBodyInertia` with a density, (5) wraps STEP with explicit units, and (6) passes `OCCGeometry` and the named
  faces to the mesher of `exudyn.FEM`. netgen.occ is an optional dependency, imported at the point of use.

---

## 1. General conventions and pitfalls

- **Angles**: `Rotate`, `Revolve`, `Rotation`, `WorkPlane.Rotate`, `WorkPlane.Arc` take **degrees**; `Cone(...,
  angle)` takes the sector angle in **radians** (`2*pi` for a full cone). Geometric parameters of curves are in their
  own parameter (radians for circles).
- **Return types**: booleans, `Glue`, `Fuse` and most modeling operations return a `TopoDS_Shape` that is a
  **COMPOUND**, also when it holds one solid. `shape.type` gives the type as `TopAbs_ShapeEnum` (compare with
  `occ.SOLID`, or use `shape.type.name`; the docstring says string); `shape.solids[0]` gives the solid. `mass` of a compound is the **volume** of its solids, so a boolean of faces has mass 0 (use
  `.faces[0].mass`).
- **Duplicates**: `shape.edges` and `shape.vertices` are explorers over the faces and list shared sub-shapes several
  times: a box gives 24 edges and 48 vertices (and 6 faces). Shapes hash with `IsSame`, so `set(shape.edges)` or
  `OCCGeometry(shape).edges` give the 12 unique edges.
- **Signed values**: `face.mass` is the signed area (negative for a clockwise outer wire) and the volume of a solid
  is negative when the solid is inside out. `Reversed()` fixes both.
- **Points and vectors**: functions take `gp_Pnt`, `gp_Vec`, `gp_Dir`, but tuples are converted implicitly
  (`occ.Box((0,0,0), (1,2,3))`). `occ.X`, `occ.Y`, `occ.Z` are the unit vectors as `gp_Vec`.
- **Errors**: OCC exceptions arrive as `netgen.occ.OCCException` (e.g. `Standard_ConstructionError`,
  `Standard_TypeMismatch: TopoDS::Wire`) or as `netgen.libngpy._meshing.NgException`; pybind11 type errors as
  `TypeError`. Some invalid inputs crash the process (section 19).
- **Printing**: `str(shape)` and `str(face)` give the OCC DumpJson text (section 14), not a short description.
  `str(gp_Vec2d)` raises `TypeError` (the `__str__` of `gp_Vec` is bound to it).
- **Global properties**: names, colors and mesh sizes are stored in a global table keyed by the shape;
  `occ.ResetGlobalShapeProperties()` clears all of them, including those of the predefined shapes.

```python
box = occ.Box((0,0,0), (1,2,3))
assert box.type == occ.SOLID and box.type.name == 'SOLID' and len(box.faces) == 6
assert len(box.edges) == 24 and len(set(box.edges)) == 12          #explorer with duplicates
assert len(occ.OCCGeometry(box).edges) == 12
cut = box - occ.Box((0.5,0.5,0.5), (2,3,4))
assert cut.type == occ.COMPOUND and cut.solids[0].type == occ.SOLID
assert abs(cut.mass - (6 - 0.5*1.5*2.5)) < 1e-12                   #mass of a compound = volume
```

---

## 2. Points, vectors, axes and transformations

| class | created by | members |
|---|---|---|
| `gp_Pnt`, `gp_Pnt2d` | `occ.Pnt(x,y,z)`, `occ.Pnt(x,y)`, `occ.Pnt([x,y,z])`, tuples | `x`, `y`, `z`; `p+v`, `p-p` |
| `gp_Vec`, `gp_Vec2d` | `occ.Vec(...)`, `occ.X/Y/Z` | `x`, `y`, `z`, `Norm()`, `+ - *` (scalar), `^` (cross) |
| `gp_Dir`, `gp_Dir2d` | `occ.Dir(...)`, tuples | normalized on creation |
| `Axis` (`gp_Ax1`) | `occ.Axis(p, d)` | point and direction; for `Rotate`, `Revolve`, `Mirror` (180 deg rotation) |
| `gp_Ax2` | `occ.gp_Ax2(p, d)`, `occ.gp_Ax2(axes)` | for `Cone`, `Cylinder` |
| `Axes` (`gp_Ax3`) | `occ.Axes(p=(0,0,0), n=Z, h=X)` | a frame: origin `p`, normal `n`, x-direction `h`; for `WorkPlane`, `Mirror`, `CrossSection` |
| `gp_Ax2d` | `occ.gp_Ax2d(p2d, d2d)` | for `Ellipse` and the `WorkPlane` position |
| `gp_Trsf` | static functions below | `t(shape)` applies it, `t1*t2`, `Inverted()` |
| `gp_GTrsf` | `occ.gp_GTrsf(mat9, vec3)` | general affine map (non-uniform scaling), `g(shape)` |
| `gp_Mat` | `shape.inertia` | `M[i,j]` |
| `TopLoc_Location` | `occ.TopLoc_Location(trsf)` | `shape.Located(loc)`, `shape.location`, `Transformation()` |

`gp_Trsf` has the static functions `Translation(v)`, `Rotation(axis, deg)`, `Scale(p, s)`, `Mirror(axis or axes)`
and `Transformation(axes1, axes2)`. **`Transformation(A1, A2)` is the change of coordinates** from `A1` to `A2`
(OCC `SetTransformation`): it maps a point given in `A1` to its coordinates in `A2`. The placement that moves a part
modeled in frame `A1` into frame `A2` is `Transformation(A2, A1)`.

The shape functions `Move(v)`, `Rotate(axis, deg)`, `Mirror(axes or axis)` and `Scale(p, s)` return new shapes; the
original is unchanged. `Mirror(Axes(p, n))` mirrors at the plane through `p` with normal `n`; the default `h=X` must
not be parallel to `n`, so pass `h` explicitly when `n` is `X` (otherwise
`gp_Dir::CrossCross() - result vector has zero norm`).

```python
box = occ.Box((0,0,0), (1,1,1))
b1 = box.Move((1,0,0)).Rotate(occ.Axis((0,0,0), occ.Z), 90)
lo, hi = b1.bounding_box
assert np.allclose([lo.x, lo.y, hi.x, hi.y], [-1, 1, 0, 2], atol=1e-6)   #bounding box has a gap of 1e-7
m = box.Mirror(occ.Axes((0,0,0), n=occ.X, h=occ.Y))                     #mirror at the plane x=0
assert np.isclose(m.center.x, -0.5)
#placement from frame A1 (identity) into frame A2
A1 = occ.Axes()
A2 = occ.Axes((5,0,0), n=occ.Z, h=occ.Y)              #x-axis of A2 points to global y
t = occ.gp_Trsf.Transformation(A2, A1)
c = t(box).center
assert np.allclose([c.x, c.y, c.z], [5-0.5, 0.5, 0.5])
#non-uniform scaling with gp_GTrsf: a sphere becomes an ellipsoid
e = occ.gp_GTrsf([2,0,0, 0,1,0, 0,0,0.5])(occ.Sphere((0,0,0), 1))
assert abs(e.mass - 4/3*pi) < 1e-3                    #det = 1: B-spline approximation, volume 4/3*pi within 1e-3
```

`bounding_box` is a tuple of two `gp_Pnt` with the OCC tolerance gap (about 1e-7); `np.array(shape.bounding_box)`
does not work, convert the points with `.x, .y, .z`.

---

## 3. Shapes, topology and ListOfShapes

`TopoDS_Shape` and its subclasses `Vertex`, `Edge`, `Wire`, `Face`, `Solid`, `Compound` (there is no `Shell` class;
`shells` returns `TopoDS_Shape` objects of type `SHELL`).

| member | meaning |
|---|---|
| `type` | `TopAbs_ShapeEnum` (`occ.SOLID`, `occ.FACE`, ...); `ShapeType()` returns `None` |
| `solids`, `shells`, `faces`, `wires`, `edges`, `vertices` | `ListOfShapes` of the sub-shapes (with duplicates for edges and vertices, see section 1) |
| `SubShapes(occ.FACE)` | the same through `TopAbs_ShapeEnum` |
| `bounding_box`, `center`, `mass`, `inertia`, `Properties()` | geometry; `Properties()` returns `(mass, (x, y, z))` |
| `name`, `col`, `maxh`, `hpref`, `layer`, `bc(name)`, `mat(name)` | attributes (section 13) |
| `Reversed()`, `location`, `Located(loc)` | orientation and placement |
| `Distance(other)` | minimal distance (`BRepExtrema_DistShapeShape`); the closest points are not returned |
| `SetTolerance`, `LimitTolerance` | change the OCC tolerances |
| `UnifySameDomain(unifyEdges, unifyFaces, concatBSplines)` | merge coplanar faces and collinear edges (after booleans) |
| `__hash__`, `__eq__` | `IsSame` (same TShape and location, any orientation) |
| `Vertex.p`, `Edge.start/end/Value(s)/Tangent(s)/parameter_interval` | sub-shape geometry |
| `Face.surf` | the `Geom_Surface`: `Value(u,v)`, `D1(u,v)`, `Normal(u,v)` (no UV bounds, no type) |

`ListOfShapes` is a list with the extra members `solids ... vertices`, `Sorted(dir)`, `Max(dir)`, `Min(dir)`,
`Nearest(p)`, selection by name `[name]` and by interval `[occ.X > 0.5]`, the setters `name`, `col`, `maxh`, `hpref`,
`quad_dominated` for all its members, `Identify(...)`, `+` (concatenation) and `*` (intersection of two lists).

```python
box = occ.Box((0,0,0), (1,2,3))
f = box.faces.Max(occ.Z)                       #face with the largest center z
assert abs(f.center.z - 3) < 1e-12 and abs(f.mass - 2) < 1e-12
e = f.edges.Max(occ.Y)
assert abs(e.mass - 1) < 1e-12                 #length of the edge
assert abs(box.faces.Min(occ.X).Distance(box.faces.Max(occ.X)) - 1) < 1e-12
assert len(box.faces[occ.Z > 2.5]) == 1 and len(box.faces[(occ.Z > 0.1) & (occ.Z < 2.9)]) == 4
v = box.vertices.Nearest(occ.Pnt(1,2,3))
assert (v.p.x, v.p.y, v.p.z) == (1, 2, 3)
```

Pitfalls:

- `Vertex.center` is (0,0,0), so the interval selection `vertices[occ.X > 0.5]` finds nothing; `Max`, `Min` and
  `Nearest` use the vertex point and work.
- `DirectionalInterval` supports `<`, `>` and `&`, not `*` (`TypeError`); `&` prints the debug text `and of
  intervals` to stdout.
- A property of a compound cannot be read: `(box - other).name` raises
  `NgException: Cannot query properties of compound shapes`; use `.solids[0].name`.

---

## 4. Primitives

| function | returns | remark |
|---|---|---|
| `Box(p1, p2)` | `Solid` | two opposite corners |
| `Sphere(c, r)` | `Solid` | no partial sphere |
| `Cylinder(p, d, r, h, bottom=None, top=None, mantle=None)` | `Solid` | the optional strings name the faces; `h<0` raises `Standard_ConstructionError` |
| `Cylinder(gp_Ax2, r, h)` | `Solid` | |
| `Cone(gp_Ax2, r1, r2, h, angle)` | `Solid` | `angle` = sector angle in **radians**; `2*pi` for a full cone; the docstring says "semi-angle", which is wrong |
| `Ellipsoid(axes, r1, r2, r3=None)` | `TopoDS_Shape` | B-spline surface; `r3` defaults to `r2` |
| `HalfSpace(p, n)` | `TopoDS_Shape` | the infinite half space opposite to `n`, for booleans |
| `unit_cube`, `unit_square` | predefined | `unit_cube` has named faces `left right front back bottom top` |

There is **no torus and no wedge**: revolve a circle (`WorkPlane.Circle` + `Revolve`) or extrude a triangle. A
partial sphere is a boolean with a box or a half space.

```python
cyl = occ.Cylinder((0,0,0), occ.Z, r=0.5, h=2, bottom='bot', top='top', mantle='mantle')
assert abs(cyl.mass - pi*0.25*2) < 1e-10 and len(cyl.faces['mantle']) == 1
cone = occ.Cone(occ.gp_Ax2((0,0,0), occ.Z), 1, 0.5, 2, 2*pi)
assert abs(cone.mass - pi*2/3*(1 + 0.5 + 0.25)) < 1e-10
half = occ.Cone(occ.gp_Ax2((0,0,0), occ.Z), 1, 0.5, 2, pi)   #half cone (sector angle pi)
assert abs(half.mass - cone.mass/2) < 1e-10
torus = occ.WorkPlane(occ.Axes((0,0,0), n=occ.Y, h=occ.X)).MoveTo(2, 0).Circle(0.5).Face().Revolve(occ.Axis((0,0,0), occ.Z), 360)
assert abs(torus.mass - 2*pi**2*2*0.25) < 1e-8
wedge = occ.WorkPlane().MoveTo(0,0).LineTo(1,0).LineTo(0,1).Close().Face().Extrude(2)
assert abs(wedge.mass - 1) < 1e-12
```

---

## 5. The WorkPlane and 2D profiles

`occ.WorkPlane(axes=Axes(), pos=gp_Ax2d)` draws in the plane of `axes`: the horizontal coordinate `h` along
`axes.h`, the vertical `v` along `n x h`. With `n=Y` and `h=X`, `v` points to **-Z** (take `n=-Y` to draw in the
x-z plane with `v` up). Every call returns the work plane, so calls chain.

| method | meaning |
|---|---|
| `MoveTo(h, v)`, `Move(l)` | start a new wire at a point, or move along the current direction |
| `Direction(dh, dv)`, `Rotate(deg)` | set or turn the current direction |
| `Line(l, name=None)`, `Line(dx, dy, name=None)`, `LineTo(h, v, name=None)` | straight edges; **no `maxh`** argument (set `edge.maxh` afterwards) |
| `Arc(r, deg, name=None, maxh=None)` | arc tangent to the current direction, positive = left |
| `ArcTo(h, v, t, name=None, maxh=None)` | arc to a point with the tangent `t` (gp_Vec2d) at the start |
| `Spline(points, periodic=False, tol=1e-8, tangents={}, start_from_localpos=True, name=None)` | interpolating spline through 2D points |
| `Rectangle(l, w, name=None)`, `RectangleC(l, w, name=None)` | closed rectangle from the current point, or centered |
| `Circle(r)`, `Circle(h, v, r)`, `Ellipse(major, minor)` | closed wires |
| `Close(name=None)` | closes the wire with a line to its start |
| `NameVertex(name)` | names the current vertex |
| `Offset(d)` | offsets the last wire (positive = outward); used for walls |
| `Reverse()` | reverses the last wire: **needed for every hole** |
| `Finish()` | ends an open wire |
| `Face()`, `Wire()`, `Last()`, `Wires()` | the result: the face of all closed wires (first = outer), the last wire, all wires |
| `cur_loc`, `cur_dir`, `start_pnt` | state (`gp_Pnt2d`, `gp_Vec2d`; `str(cur_dir)` raises `TypeError`) |

**Holes**: an inner wire must run in the opposite sense. Call `.Reverse()` after drawing it. Without it the area of
the hole is **added** to the face and no error is raised.

**Orientation**: a profile drawn clockwise gives a face with negative area, and its extrusion is an inside-out solid
with negative volume; `Reversed()` fixes it. Draw counterclockwise.

**Names**: the names of the edges become the names of the side faces after `Extrude` or `Revolve`; the name of the
profile face goes to the bottom face (the start face of the extrusion).

```python
wp = occ.WorkPlane()
wp.Rectangle(4, 2, name='side')
wp.MoveTo(1, 1).Circle(0.5).Reverse()                      #hole
wp.MoveTo(3, 1).Circle(0.3)                                #forgotten Reverse: area added
f = wp.Face()
assert abs(f.mass - (8 - pi*0.25 + pi*0.09)) < 1e-10
L = occ.WorkPlane().MoveTo(0,0).Line(3, name='bottom').Rotate(90).Line(1).Rotate(90).Line(2) \
    .Rotate(-90).Line(2).Rotate(90).Line(1).Close(name='left').Face()
assert abs(L.mass - (3 + 2)) < 1e-12                       #L-profile 3x1 + 1x2
s = L.Extrude(0.5)
assert len(s.faces['bottom']) == 1 and len(s.faces['left']) == 1
cw = occ.WorkPlane().MoveTo(0,0).LineTo(0,1).LineTo(1,1).LineTo(1,0).Close().Face()
assert cw.mass < 0 and cw.Extrude(1).mass < 0 and abs(cw.Extrude(1).Reversed().mass - 1) < 1e-12
slot = occ.WorkPlane().MoveTo(0,0).Line(2).Arc(0.5, 180).Line(2).Arc(0.5, 180).Face()
assert abs(slot.mass - (2 + pi*0.25)) < 1e-10
```

`Offset` of the work plane creates the offset wire of the last closed wire; `Wire.Offset(face, d, joinType,
openResult)` does the same for a given wire and returns a `TopoDS_Shape` of type `WIRE`: wrap it with
`occ.Face(occ.Wire([w]))` (`occ.Face(w)` raises `Standard_TypeMismatch: TopoDS::Face`).

```python
outer = occ.WorkPlane().RectangleC(2, 1).Wire()
f = occ.Face(outer)
w = outer.Offset(f, 0.1, 'arc', False)
assert w.type == occ.WIRE
fo = occ.Face(occ.Wire([w]))
assert abs(fo.mass - (2.2*1.2 - (4 - pi)*0.01)) < 1e-6
```

---

## 6. Curves, wires and faces

| function | returns |
|---|---|
| `Segment(p1, p2)` | `Edge` (3D) or `Geom2d_Curve` (2D points) |
| `Circle(center, normal, r)` | `Edge`; `Circle(p2d, r)` a `Geom2d_Curve` |
| `ArcOfCircle(p1, p2, p3)`, `ArcOfCircle(p1, v, p2)` | arc through three points, or with a start tangent |
| `Ellipse(gp_Ax2d, major, minor)` | `Geom2d_Curve` |
| `BezierCurve(points)` | `Edge` |
| `BSplineCurve(poles, degree)` | `Edge` with **uniform unclamped knots**: it does not start at the first pole ("experimental") |
| `SplineInterpolation(points, periodic=False, tol=1e-8, tangents={})` | `Edge` (3D) or `Geom2d_Curve` (2D) through the points; `tangents` maps an index to a vector |
| `SplineApproximation(points, approx_type, deg_min=3, deg_max=8, continuity=C2, tol=1e-8)` | approximating spline |
| `MakePolygon(vertices)` | `Wire` through `Vertex` objects; it is **not closed** automatically: repeat the first vertex |
| `Wire(edge)`, `Wire(list of edges)` | a wire; the list may be unordered |
| `ConnectEdgesToWires(edges, tol=1e-8, shared=True)` | list of `Wire`; with `shared=True` separate `Segment` edges are **not** joined (only edges sharing vertices); use `shared=False` |
| `Face(wire)`, `Face(face, wire)`, `Face(face, [wires])` | planar face of a closed wire, or a face on the surface of `face` bounded by wires; `Face` of an **open** wire crashed for the wires of `ConnectEdgesToWires` and gave a wrong face for an open `MakePolygon` |
| `Edge(v1, v2)`, `Edge(geom2d, face)` | an edge between vertices, or a 2D curve on a face |
| `Geom2d_Curve.Trim(a, b)`, `.Edge()`, `.Wire()`, `.Face()`, `.Value(t)` | 2D curves in the x-y plane |
| `Edge.Split(*params)`, `Edge.Extend(point, continuity=1, after=True)`, `Edge.partition` | split at parameters, extend to a point (spline edges only; a straight `Segment` crashes), mesh partition |

```python
p = [occ.Pnt(0,0,0), occ.Pnt(1,0,0), occ.Pnt(1,1,0), occ.Pnt(0,1,0)]
segs = [occ.Segment(p[i], p[(i+1)%4]) for i in range(4)]
assert len(occ.ConnectEdgesToWires(segs)) == 4                    #shared=True does not join them
wires = occ.ConnectEdgesToWires(segs, shared=False)
assert len(wires) == 1 and abs(occ.Face(wires[0]).mass - 1) < 1e-12
assert abs(occ.Face(occ.Wire([segs[2], segs[0], segs[3], segs[1]])).mass - 1) < 1e-12  #unordered list
arc = occ.ArcOfCircle(occ.Pnt(1,0,0), occ.Pnt(0,1,0), occ.Pnt(-1,0,0))
assert abs(arc.mass - pi) < 1e-12
spl = occ.SplineInterpolation([occ.Pnt(0,0,0), occ.Pnt(1,1,0), occ.Pnt(2,0,0)])
assert abs(spl.start.x) < 1e-12 and abs(spl.end.x - 2) < 1e-12
bs = occ.BSplineCurve([occ.Pnt(0,0,0), occ.Pnt(1,1,0), occ.Pnt(2,0,0), occ.Pnt(3,1,0)], 2)
assert bs.start.x > 0.1                                          #unclamped: does not start at the first pole
c2 = occ.Circle(occ.Pnt(0,0), 1).Face()                          #Geom2d_Curve -> face in the x-y plane
assert abs(c2.mass - pi) < 1e-10
a, b = arc.parameter_interval
assert abs(b - a - pi) < 1e-12 and abs(arc.Value(a).x - 1) < 1e-12
```

---

## 7. Extrude, revolve and prism

| function | remark |
|---|---|
| `shape.Extrude(h, dir=None, identify=False, idtype=CLOSESURFACES, idname='extrusion')` | extrudes along the face normal, or along `h*dir` (**`dir` is not normalized**); `identify=True` identifies the bottom and top faces for meshing (thin layers, periodic) |
| `shape.Extrude(v)` | along the vector `v` |
| `Prism(face, v)` | the same as `Extrude(v)` |
| `shape.Revolve(axis, deg)`, `Revolve(shape, axis, deg)` | faces become solids, edges become faces; revolving a **solid** raises `Standard_NoSuchObject: Solids are not Processed` |

```python
f = occ.WorkPlane().RectangleC(1, 1).Face()
assert abs(f.Extrude(2).mass - 2) < 1e-12
assert abs(f.Extrude(1, occ.Vec(0,0,3)).mass - 3) < 1e-12        #dir not normalized
assert abs(f.Extrude(occ.Vec(1,0,1)).mass - 1) < 1e-12           #oblique prism: base area times height
ring = occ.WorkPlane(occ.Axes((0,0,0), n=-occ.Y, h=occ.X)).MoveTo(1,0).Rectangle(0.5, 1).Face()
r = ring.Revolve(occ.Axis((0,0,0), occ.Z), 90)                   #quarter of a tube
assert abs(r.mass - pi/4*(1.5**2 - 1)*1) < 1e-10
```

---

## 8. Booleans and Glue

| operation | remark |
|---|---|
| `a + b` | fuse (`BRepAlgoAPI_Fuse`); result is a COMPOUND; the internal faces are removed; `UnifySameDomain()` merges coplanar pieces that remain |
| `a - b` | cut |
| `a * b` | common (intersection) |
| `occ.Fuse([shapes])` | fuses a list pairwise |
| `occ.Glue([shapes])`, `occ.Glue(compound)` | general fuse that **keeps all solids** and makes their shared faces common: the mesh of the glued solids is conforming. `OCCGeometry(shape).Glue()` does the same in place |
| `occ.Compound([shapes])` | a plain container; the solids are meshed independently (no shared nodes) |
| `shape.CrossSection(axes)` | section by the plane of `axes` (a face or compound of faces); no general section curves |

Names and colors of the faces are kept by booleans; a face cut into pieces gives every piece the name. A fuse with an
unnamed shape loses the **solid** name. `mass` of a boolean of faces (2D) is 0, because the compound measures its
solids: use `.faces[0].mass`.

```python
a = occ.Box((0,0,0), (2,1,1)); a.faces.Max(occ.Z).name = 'top'; a.name = 'A'
b = occ.Cylinder((1,0.5,0), occ.Z, 0.3, 1)
c = a - b
assert abs(c.mass - (2 - pi*0.09)) < 1e-10
assert len(c.faces['top']) == 1 and c.solids[0].name == 'A'
u = a + occ.Box((1,0,0), (3,1,1))
assert abs(u.mass - 3) < 1e-12 and len(u.UnifySameDomain().faces) == 6
g = occ.Glue([occ.Box((0,0,0), (1,1,1)), occ.Box((1,0,0), (2,1,1))])
assert len(g.solids) == 2 and len(occ.OCCGeometry(g).faces) == 11      #shared face counted once
sec = occ.Sphere((0,0,0), 1).CrossSection(occ.Axes((0,0,0.5), n=occ.Z))
assert abs(sec.faces[0].mass - pi*0.75) < 1e-6
```

---

## 9. Fillets and chamfers

| method | remark |
|---|---|
| `shape.MakeFillet(edges, r)` | constant radius on the listed edges |
| `shape.MakeFillet([(edge, r), ...])` | a radius per edge; no variable radius along an edge, no two-radius fillet |
| `shape.MakeChamfer(edges, d)` | symmetric chamfer only (no two distances, no distance-angle) |
| `occ.MakeFillet(...)` (free function) | deprecated: raises `call 'shape.MakeFilled'` (sic) |

The new faces along the edges are named `'fillet'` and `'chamfer'` automatically; the blend faces at the corners
where three fillets meet stay unnamed; other names survive. Pitfalls:

- The edges must belong to the shape itself (not to a copy): otherwise `There are no suitable edges for chamfer or
  fillet`. Only edges are accepted: a face raises `Standard_TypeMismatch: TopoDS::Edge`.
- Where the roundings of two listed edges of one face meet, the result is wrong: a radius of half their distance
  (`r=0.5` on all edges of a unit cube) **crashes**, also `MakeChamfer`, and a larger one returns an **invalid shape
  without an error** (`r=0.6`: a volume larger than the box). A single rounding too large for its faces raises
  `StdFail_NotDone`; the other edges of the faces do not matter (a fillet next to a facet of 8.6 mm works; boxes,
  slots, faceted faces and cylinders tried with netgen 6.2.2608).
- The corners of `MakeChamfer` on three edges of a box corner are flat triangles; each corner removes `d^3/12` more
  than the sum of the edge chamfers.
- There is no 2D fillet of a wire (round the profile with `WorkPlane.Arc` instead) and no draft angle.

```python
box = occ.Box((0,0,0), (1,1,1))
r = 0.1
f = box.MakeFillet(box.edges, r)                 #all 12 edges (duplicates are ignored)
vol = 1 - 12*(r**2 - pi*r**2/4)*(1 - 2*r) - 8*(r**3 - pi*r**3/6)
assert abs(f.mass - vol) < 1e-8 and len(f.faces['fillet']) == 12 and len(f.faces) == 6 + 12 + 8
top = box.faces.Max(occ.Z)
c = box.MakeChamfer(top.edges, 0.2)
assert abs(c.mass - (1 - 4*0.2**2/2 + 4*0.2**3/3)) < 1e-10   #mitered corners: 4 overlaps d^3/3
```

---

## 10. Offsets and thick solids

| method | remark |
|---|---|
| `shape.Offset(d, tol, intersection=False, joinType='arc', removeIntersectingEdges=False, identification_name=None)` | offset solid; `joinType='arc'` rounds the convex edges, `'intersection'` extends the faces; negative `d` shrinks |
| `shape.MakeThickSolid(facestoremove, offset, tol, intersection=False, joinType='arc', removeIntersectingEdges=False)` | hollow body with the listed faces opened; negative offset = wall inside |
| `occ.MakeThickSolid(shape, faces, offset, tol)` | the same as a free function |
| `WorkPlane.Offset(d)`, `Wire.Offset(face, d, joinType, openResult)` | 2D offsets (section 5) |

`MakeThickSolid` with an empty face list returns the offset solid, not a hollow body with a closed cavity. On a box
with filleted edges and the top removed it returns an **invalid** shape (the top face is still there, plus a face of
area -0.96); its tessellation reports `cannot visualize face 27` and crashes, and Netgen reports `OCC-Triangulation
could not be built for face 27`. The safe way to a hollow part is a boolean: outer solid minus an inner solid.

```python
box = occ.Box((0,0,0), (1,1,1))
o = box.Offset(0.1, 1e-6)                                       #rounded edges and corners
assert abs(o.mass - (1 + 6*0.1 + 12*pi*0.01/4 + 4/3*pi*0.001)) < 1e-6
oi = box.Offset(0.1, 1e-6, joinType='intersection')
assert abs(oi.mass - 1.2**3) < 1e-8
cup = box.MakeThickSolid([box.faces.Max(occ.Z)], -0.1, 1e-6)    #open top, wall inside
assert abs(cup.mass - (1 - 0.8*0.8*0.9)) < 1e-8
```

---

## 11. Sweeps, lofts and helices

| function | remark |
|---|---|
| `Pipe(spine, profile, twist=None, auxspine=None)` | sweeps a face or wire along a wire; `twist` raises `NgException: twist not implemented`; a solid profile raises `BRepFill_Pipe::profile contains solids`; `auxspine` gives a binormal guide (helices with a fixed profile orientation) |
| `PipeShell(spine, profile or [profiles], auxspine=None)` | `BRepOffsetAPI_MakePipeShell` with one or more profiles; no law or contact modes |
| `ThruSections(wires, solid=True)` | loft through wires; the docstring allows vertices as end sections, but they raise `Standard_TypeMismatch: TopoDS::Wire` |

**Lofts** need sections with the **same number of edges**: a square (4 edges) to a circle (1 edge) gives a twisted,
self-intersecting loft without an error (B-rep volume 0.316, tessellated volume 0.251, bounding box beyond the
sections). Draw the circle as 4 arcs: the loft is then consistent (0.741 by both).

**Helices** have no function. They are a spline through points (`SplineInterpolation`) or an edge on a cylinder
(`Edge(Geom2d_Curve, face)` with a 2D line on the cylinder face). The thread and the spring of `14_complexParts.py`
use a sampled helix as spine and an `auxspine` helix of a larger radius to keep the profile radial.

```python
spine = occ.Wire([occ.Segment(occ.Pnt(0,0,0), occ.Pnt(0,0,2))])
prof = occ.WorkPlane().Circle(0.2).Face()
pipe = occ.Pipe(spine, prof)
assert abs(pipe.mass - pi*0.04*2) < 1e-8
#bent pipe: quarter circle with radius 1
arc = occ.Wire([occ.ArcOfCircle(occ.Pnt(0,0,0), occ.Pnt(1-np.cos(pi/4),0,np.sin(pi/4)), occ.Pnt(1,0,1))])
bent = occ.Pipe(arc, prof)
assert abs(bent.mass - pi*0.04*pi/2) < 1e-6
w1 = occ.WorkPlane().RectangleC(1, 1).Wire()
w2 = occ.WorkPlane(occ.Axes((0,0,1), n=occ.Z, h=occ.X)).RectangleC(0.5, 0.5).Wire()
frustum = occ.ThruSections([w1, w2])
assert abs(frustum.mass - 1/3*(1 + 0.25 + 0.5)) < 1e-10
try:
    occ.ThruSections([w1, occ.Vertex(occ.Pnt(0,0,1))])
    raise RuntimeError('expected failure')
except Exception as e:
    assert 'TopoDS::Wire' in str(e)
```

---

## 12. Spline and Bezier surfaces

| function | remark |
|---|---|
| `SplineSurfaceInterpolation(points, approx_type=ChordLength, periodic=False, degen_tol=1e-8)` | points as numpy array (nu, nv, 3) |
| `SplineSurfaceApproximation(points, approx_type, deg_min=3, deg_max=8, continuity=C2, tol=1e-3, periodic=False, degen_tol=1e-8)` | |
| `BezierSurface(poles, weights=None, tol=1e-7)` | rational with weights |
| `Sew(faces, tolerance=1e-6, non_manifold=False)` | sews faces to a shell; `occ.Solid(shell)` makes a solid, which may be **inside out**: check the volume sign and use `Reversed()` |
| `Face.Extend(length, continuity=1, u_direction=True, after=True)`, `Face.ProjectWire(wire)` | extension; the projection of a circle on a sphere returned an incomplete edge (length 0.93 instead of 1.88) |
| `Face.surf.Value(u, v)`, `D1(u, v)`, `Normal(u, v)` | evaluation; no UV bounds, isolines, curvature or point projection |

```python
u = np.linspace(0, 1, 5); v = np.linspace(0, 1, 4)
pts = np.array([[[x, y, 0.1*np.sin(pi*x)*np.cos(pi*y)] for y in v] for x in u])
s = occ.SplineSurfaceInterpolation(pts)
assert s.type == occ.FACE and 1 < s.mass < 1.05                #area slightly larger than the unit square
p = s.surf.Value(0, 0)
assert abs(p.x) < 1e-10 and abs(p.y) < 1e-10
bz = occ.BezierSurface(np.array([[[0,0,0],[0,1,0]],[[1,0,0],[1,1,1]]], dtype=float))
assert abs(bz.surf.Value(1, 1).z - 1) < 1e-12
#tetrahedron from sewn faces
P = [occ.Pnt(0,0,0), occ.Pnt(1,0,0), occ.Pnt(0,1,0), occ.Pnt(0,0,1)]
tris = [(0,2,1), (0,1,3), (1,2,3), (0,3,2)]
faces = [occ.Face(occ.MakePolygon([occ.Vertex(P[i]) for i in t + t[:1]])) for t in tris]
solid = occ.Solid(occ.Sew(faces))
if solid.mass < 0: solid = solid.Reversed()
assert abs(solid.mass - 1/6) < 1e-12
```

---

## 13. Selections, names, colors and mesh sizes

Attributes are set on a shape or on a `ListOfShapes` (for all of its members):

| attribute | meaning |
|---|---|
| `name` | string; for faces the boundary name of the mesh, for solids the material name |
| `col` | color as a list of 3 or 4 floats (RGBA); reads `None` if not set |
| `maxh` | maximal mesh size (face, edge, solid) |
| `hpref` | number of geometric refinement levels toward the shape (edges, vertices) |
| `layer` | layer number (integer) |
| `quad_dominated` | meshing hint for faces |
| `bc(name)`, `mat(name)` | set the name of all faces, or of the solid, and return the shape (for chaining) |

Selection: `shape.faces['name']` (exact name), `shape.faces[occ.Z > 0.9]` (center in an interval), `Max(dir)`,
`Min(dir)`, `Sorted(dir)`, `Nearest(point)`, and the set operations `+` and `*` of lists.

What **keeps the names** (face, edge and solid names, colors, maxh), checked:
`Move`, `Rotate`, `Mirror`, `Scale`, `gp_Trsf(shape)`, `-`, `+`, `*`, `Glue`, `MakeFillet`, `MakeChamfer`,
`UnifySameDomain`, `MakeThickSolid`, `WriteStep`/`OCCGeometry(file)`. A fuse with an unnamed shape loses the solid
name. The names of `WorkPlane` edges go to the side faces of `Extrude` and `Revolve`. BREP files lose all attributes.

```python
box = occ.Box((0,0,0), (1,1,1)).bc('wall').mat('steel')
box.faces.Max(occ.Z).name = 'lid'
box.faces.Max(occ.Z).col = [1, 0, 0]
box.faces.Max(occ.Z).maxh = 0.05
part = box.Move((1,0,0)).Rotate(occ.Axis((0,0,0), occ.Z), 30) - occ.Sphere((1.5,0.5,1), 0.3)
part = part.MakeFillet(part.faces['lid'].edges, 0.05)
assert part.solids[0].name == 'steel'
lid = part.faces['lid']
assert len(lid) == 1 and list(lid[0].col)[:3] == [1, 0, 0] and abs(lid[0].maxh - 0.05) < 1e-12
assert len(part.faces['fillet']) == 4 and len(part.faces['wall']) >= 5
geo = occ.OCCGeometry(part)
assert sorted(set(f.name for f in geo.faces)) == ['fillet', 'lid', 'wall']
```

---

## 14. Surface types and parameters (the DumpJson text)

netgen.occ has no function for the type of a surface or a curve or for their parameters. `str(face)` returns the
OCC `DumpJson` text of the shape, which contains them: the surface class (`Geom_Plane`, `Geom_CylindricalSurface`,
`Geom_ConicalSurface`, `Geom_SphericalSurface`, `Geom_ToroidalSurface`, `Geom_BSplineSurface`, ...), the axes
(`Location`, `Direction`, `XDirection`), `radius`, `majorRadius`/`minorRadius`, `semiAngle`, the curve classes of the
edges (`Geom_Line`, `Geom_Circle` with `radius`), the location of the shape and its orientation `"Orient"` (0
FORWARD, 1 REVERSED). The numbers have **6 significant digits**; exact values come from evaluations of `surf.Value`
and `surf.Normal`. The format is that of OCCT 7.8 and may change with the OCC version.

The orientation of a face within its shape is the **last** `"Orient"` in the text; it is needed to orient the
triangles of the tessellation (section 17).

```python
import re
cyl = occ.Cylinder((1,2,0), occ.Z, 0.5, 2)
mantle = [f for f in cyl.faces if 'Geom_CylindricalSurface' in str(f)][0]
txt = str(mantle)
radius = float(re.search(r'"radius": ([-0-9.e]+)', txt).group(1))
assert abs(radius - 0.5) < 1e-6
assert '"Orient": ' in txt
reversedFaces = [re.findall(r'"Orient": (\d)', str(f))[-1] == '1' for f in occ.Box((0,0,0),(1,1,1)).faces]
assert sum(reversedFaces) == 3                       #3 of the 6 box faces are REVERSED
#exact axis of the cylinder from the surface: points of an isoline v=const lie on a circle
s = mantle.surf
pts = np.array([[s.Value(u, 0).x, s.Value(u, 0).y] for u in [0, pi/2, pi]])
center = 0.5*(pts[0] + pts[2])
assert np.allclose(center, [1, 2], atol=1e-12)
```

A sketch of the query that `exudyn.geometry` needs, as it is prototyped in `10_selectionsNames.py`: the surface type
from the class name, the parameters from the JSON values, refined by evaluations. The text is a JSON fragment
without the enclosing braces in places, so the regular expression approach is more robust than `json.loads`.

---

## 15. Mass properties

| member | value |
|---|---|
| `mass` | volume of a solid or compound, area of a face (signed), length of an edge or wire |
| `center` | center of mass (`gp_Pnt`) |
| `inertia` | inertia tensor **about the center of mass** for density 1 (`gp_Mat`, read with `M[i,j]`) |
| `Properties()` | `(mass, (x, y, z))`, from one integration: half the time of `mass` and `center` (each integrates) |

There is no density, no principal moments or axes and no radius of gyration; the GProp integration is accurate to
about 1e-8 relative for curved surfaces. For a rigid body of density `rho` in Exudyn:

```python
from exudyn.rigidBodyUtilities import RigidBodyInertia
rho = 7850.
shape = occ.Cylinder((0,0,0), occ.Z, 0.05, 0.4) - occ.Cylinder((0,0,0), occ.Z, 0.02, 0.4)
J = np.array([[shape.inertia[i,j] for j in range(3)] for i in range(3)])
c = shape.center
inertia = RigidBodyInertia(mass=rho*shape.mass, inertiaTensor=rho*J, com=[c.x, c.y, c.z], inertiaTensorAtCOM=True)
m = rho*pi*(0.05**2 - 0.02**2)*0.4
assert abs(inertia.mass - m) < 1e-9*m
assert abs(inertia.InertiaCOM()[2,2] - m/2*(0.05**2 + 0.02**2)) < 1e-7*inertia.InertiaCOM()[2,2]
w, V = np.linalg.eigh(J)                                       #principal moments and axes
assert np.all(w > 0)
```

The mass and inertia from an STL file (`exudyn.graphics.FromSTLfile(..., density=rho)`) of the tessellation agree
with the exact values to about 5e-6 at the default tessellation of section 17.

---

## 16. STEP, BREP, units and assemblies

| function | remark |
|---|---|
| `shape.WriteStep(filename)` | AP214 STEP, **always in millimeters**: the numbers are written unchanged and declared as `SI_UNIT(.MILLI.,.METRE.)` |
| `occ.OCCGeometry(filename, dim=3)` | reads STEP (`.step`, `.stp`), IGES (`.iges`, `.igs`) or BREP (`.brep`) by the extension, in lower case only: `.STEP`, as SolidWorks writes it, raises `Cannot load file ... Valid formats are: step, stp, brep, iges`; `.shape` is the shape |
| `shape.WriteBrep(filename, withTriangles=True, withNormals=False, version=None, binary=False)` | native OCC format; loses names, colors and mesh sizes; a binary BREP reads with the message `File was not written with this version of the topology` |
| `occ.LoadOCCGeometry(filename)` | deprecated, use `OCCGeometry(filename)` |
| `OCCGeometry.Heal(tolerance=1e-3, fixsmalledges=True, fixspotstripfaces=True, sewfaces=True, makesolids=True, splitpartitions=False)` | ShapeFix on the stored shape; prints a report |
| `OCCGeometry.GetAssemblyTree()` | `OCCAssemblyNode`: `name`, `is_assembly`, `shape`, `children` |
| `occ.From_PyOCC(shape)` | wraps a pythonOCC shape without copying |

**What STEP keeps**: face names (as names of the STEP faces), solid names, colors, and `maxh` (as
`VALUE_REPRESENTATION_ITEM('maxh')`), also when read in a new process. A STEP file written by another system in
meters or centimeters is converted to millimeters on reading (factor 1000 or 10). So the unit of the OCC model
in netgen.occ is always the millimeter at the file boundary: for an Exudyn model in meters, scale by 1000 with
`Scale` before `WriteStep` and by 0.001 after reading. There is no IGES, STL, glTF or OBJ writer, and no writer of
assemblies (a list of shapes is written as one compound). `GetAssemblyTree` of a netgen-written file has a root and
one node named `Open CASCADE STEP translator 7.8 N`.

**Assemblies of CAD systems** (checked 2026-12-19 on files of SolidWorks, Autodesk Fusion, CAD Exchanger, CATIA and
NX): the leaves of `GetAssemblyTree` carry the placed shapes (`shape.location` is the placement) and the **id** of
the STEP instance (`NEXT_ASSEMBLY_USAGE_OCCURRENCE`) as name - `NAUO1`, `NAUO2`, ... in SolidWorks, `BOOM:1` in
Autodesk, `instance_1` in CAD Exchanger; the names of the products are not reachable and are read from the STEP text
(instance -> product definition -> formation -> `PRODUCT`). A node without a name is named by its label,
`=>[0:1:1:2]`; the NIST files of CATIA and NX have one product whose leaves are its solid, construction shells and a
compound of wires. The solids of the leaves are `IsSame` with the solids of `OCCGeometry.shape`. The placement matrix
of a `gp_Trsf` is not exposed (`str` gives the translation only); a unit box `Located(location)` gives it from the
centers of its faces, exact to 1e-12. The solids of the CAD files have no names; their faces have names only from
CATIA and NX (`PartBody`, `Fill.1`, numbers).

```python
import os
part = occ.Box((0,0,0), (0.1,0.2,0.3)).bc('side')
part.faces.Max(occ.Z).name = 'top'
part.name = 'block'
part.WriteStep('doc_block.step')                                #written as mm: 0.1 mm x 0.2 mm x 0.3 mm
back = occ.OCCGeometry('doc_block.step').shape
assert abs(back.mass - 0.006) < 1e-12
assert len(back.faces['top']) == 1 and back.solids[0].name == 'block'
partMM = part.Scale((0,0,0), 1000)                              #meters -> millimeters for other CAD systems
partMM.WriteStep('doc_block_mm.step')
backM = occ.OCCGeometry('doc_block_mm.step').shape.Scale((0,0,0), 0.001)
assert abs(backM.mass - 0.006) < 1e-12 and len(backM.faces['top']) == 1
part.WriteBrep('doc_block.brep')
assert len(occ.OCCGeometry('doc_block.brep').shape.faces['top']) == 0   #BREP loses the names
for f in ['doc_block.step', 'doc_block_mm.step', 'doc_block.brep']: os.remove(f)
```

---

## 17. Tessellation and STL export

| access | remark |
|---|---|
| `OCCGeometry(shape)._visualizationData(deflection, angle)` | **private**; BRepMesh with the linear `deflection` and the `angle` (radians) between neighboring normals; returns a dict: `vertices` (flat float32, 3 per triangle, not merged), `indices` (face index per triangle, in the order of `OCCGeometry.faces`), `normals`, `edges`, `min`, `max`. The triangles of **reversed faces are not flipped** |
| `shape.MakeTriangulation()` | runs BRepMesh with fixed parameters; no output, no parameters |
| `face.Triangulation()` | fails: `Unable to convert function return value to a Python type! ... ngcore::Array<std::array<netgen::Point<3,double>,3>>`, also after `import ngsolve`; on a solid: `Triangulation: shape is not a face` |
| `shape._webgui_data()` | private; the data of the ngsolve web GUI |
| Netgen surface mesh + `mesh.Export(fn, 'STL Format')` | public; mesh with `perfstepsend=MeshingStep.MESHSURFACE`; correctly oriented, isotropic triangles of size `maxh`; slower (a complex loft: 21.8 s for 101908 triangles) |

**Recommended**: `_visualizationData` with a flip of the triangles of every reversed face (the `"Orient"` of
section 14). This is exact (no heuristic orientation needed), keeps the face index per triangle for colors and
names, and takes milliseconds. Defaults that worked for all 85 test geometries: `deflection = 1e-3 * bounding box
diagonal` and `angle = 0.15`. The angle matters for thin tubes (`angle=0.5` gave 1.2% volume error on a pipe); a
too small deflection (1e-4 of the size on a helical sweep) breaks BRepMesh (non-manifold, -76% volume). With
several solids (Glue) tessellate each solid separately, so that each surface is closed and oriented. Since the
function is private, `exudyn.geometry` must check it at import and fall back to the Netgen surface mesh.

```python
import re
def Tessellate(shape, deflection=None, angle=0.15):
    """points, triangles (outward oriented) and the face index per triangle of a solid"""
    if deflection is None:
        lo, hi = shape.bounding_box
        deflection = 1e-3*np.linalg.norm([hi.x-lo.x, hi.y-lo.y, hi.z-lo.z])
    geo = occ.OCCGeometry(shape)
    d = geo._visualizationData(deflection, angle)
    points = np.array(d['vertices'], dtype=float).reshape(-1, 3)
    faceIndex = np.array(d['indices'], dtype=int)
    trigs = np.arange(len(points)).reshape(-1, 3)
    rev = np.array([re.findall(r'"Orient": (\d)', str(f))[-1] == '1' for f in geo.faces])
    trigs[rev[faceIndex]] = trigs[rev[faceIndex]][:, [0, 2, 1]]
    return points, trigs, faceIndex

def WriteSTL(fileName, points, trigs):
    """binary STL with numpy"""
    p = points[trigs]
    n = np.cross(p[:,1]-p[:,0], p[:,2]-p[:,0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-300)[:, None]
    rec = np.zeros(len(trigs), dtype=[('n','<f4',3), ('p','<f4',(3,3)), ('a','<u2')])
    rec['n'] = n; rec['p'] = p
    with open(fileName, 'wb') as f:
        f.write(b'netgen.occ'.ljust(80, b' ')); f.write(np.uint32(len(trigs)).tobytes()); f.write(rec.tobytes())

shape = occ.Box((0,0,0), (1,1,1)) - occ.Cylinder((0.5,0.5,0), occ.Z, 0.3, 1)
points, trigs, faceIndex = Tessellate(shape)
p = points[trigs]
volume = np.sum(np.einsum('ij,ij->i', p[:,0], np.cross(p[:,1], p[:,2])))/6
assert abs(volume - shape.mass) < 1e-3*shape.mass             #positive: outward oriented
WriteSTL('doc_part.stl', points, trigs)

import exudyn.graphics as graphics
gData = graphics.FromPointsAndTrigs(points, trigs, color=graphics.color.steelblue)
gSTL = graphics.FromSTLfile('doc_part.stl', color=graphics.color.grey)
assert len(gSTL['triangles']) == len(trigs) == len(gData['triangles'])
import os; os.remove('doc_part.stl')
```

The public route through the Netgen surface mesh:

```python
from netgen.meshing import MeshingStep
shape = occ.Sphere((0,0,0), 1)
mesh = occ.OCCGeometry(shape).GenerateMesh(maxh=0.2, perfstepsend=MeshingStep.MESHSURFACE)
mesh.Export('doc_sphere.stl', 'STL Format')
import os
assert os.path.getsize('doc_sphere.stl') > 1000
os.remove('doc_sphere.stl')
```

---

## 18. Meshing with Netgen

`OCCGeometry(shape, dim=3)` holds the shape for meshing; `OCCGeometry(shape, dim=2)` meshes a face in 2D.
`geo.GenerateMesh(mp=None, maxh=..., **kwargs)` returns a `netgen.meshing.Mesh`; `shape.GenerateMesh(...)` creates
the geometry internally and returns an `ngsolve.Mesh` by default (`ngs_mesh=True`). Keyword arguments are those of
`MeshingParameters` (`maxh`, `minh`, `grading`, `segmentsperedge`, `curvaturesafety`, `quad_dominated`,
`second_order`, `perfstepsend`, ...); `netgen.meshing.meshsize` has the presets `very_coarse` ... `very_fine`.

| feature | how |
|---|---|
| boundary names | face `name` → `mesh.FaceDescriptor(i).bcname`, `mesh.GetRegionNames(dim=2)` |
| materials | solid `name` → `mesh.GetMaterial(i)`, `GetRegionNames(dim=3)` |
| nodes and elements as numpy | `mesh.Coordinates()`, `mesh.Elements3D().NumPy()['nodes']` (node numbers **1-based**, unused entries 0), `Elements2D()`, `Elements1D()` |
| local mesh size | `face.maxh`, `edge.maxh`, `solid.maxh`, `geo.SetFaceMeshsize(i, h)` (0-based face index), `hpref` |
| second order | `mesh.SecondOrder()`: TET10 with the mid nodes on the exact surface |
| conforming multi-body mesh | `Glue` (shared nodes on the common faces); a `Compound` gives independent meshes |
| periodic and thin layers | `face.Identify(other, name, IdentificationType.PERIODIC, trafo)`, `Extrude(..., identify=True)` |
| export | `mesh.Export(fn, format)` with `'Gmsh2 Format'`, `'Abaqus Format'`, `'STL Format'`, `'Neutral Format'`, ...; `mesh.Save('x.vol')`, `Mesh(dim=3).Load` |
| to Exudyn | `exudyn.FEM.FEMmodel().ImportMeshFromNGsolve(mesh, density, youngsModulus, poissonsRatio, meshOrder=1/2)` with an `ngsolve.Mesh` |

The orientation of Netgen tetrahedra is negative with the convention `det(b-a, c-a, d-a)`. A mesh with `maxh=0.002`
on the 10x10x10 mm test part had 31749 tetrahedra in 2.26 s.

```python
box = occ.Box((0,0,0), (1,1,1)).bc('wall')
box.faces.Min(occ.Z).name = 'fixed'
box.faces.Max(occ.Z).maxh = 0.1
box.name = 'steel'
geo = occ.OCCGeometry(box)
mesh = geo.GenerateMesh(maxh=0.3)
names = set(mesh.GetRegionNames(dim=2))
assert names == {'wall', 'fixed'} and mesh.GetMaterial(1) == 'steel'
tets = mesh.Elements3D().NumPy()['nodes'][:, :4] - 1
X = mesh.Coordinates()
a, b, c, d = (X[tets[:, i]] for i in range(4))
vol = -np.einsum('ij,ij->i', b-a, np.cross(c-a, d-a))/6
assert np.all(vol > 0) and abs(vol.sum() - 1) < 1e-10
#conforming mesh of two glued solids
g = occ.Glue([occ.Box((0,0,0), (1,1,1)), occ.Box((1,0,0), (2,1,1))])
m2 = occ.OCCGeometry(g).GenerateMesh(maxh=0.5)
X2 = m2.Coordinates()
assert np.sum(np.abs(X2[:, 0] - 1) < 1e-12) > 4                  #shared nodes on x=1 once
```

---

## 19. Failures, crashes and what is missing from OCC

### Crashes (the Python process ends without an exception)

| call | situation |
|---|---|
| `Cone(ax, r1, r2, h, 0)` | creates an empty shape; its tessellation crashes |
| `shape.MakeFillet(edges, r)`, `MakeChamfer` with `r` half the distance of two listed edges of one face | crash in BRepFilletAPI |
| `occ.Face(wire)` of an open wire from `ConnectEdgesToWires` | crash |
| `edge.Extend(point)` on a straight `Segment` | crash (works on spline edges) |
| tessellation (`_visualizationData`) of the invalid result of `MakeThickSolid` on a filleted box | `cannot visualize face 27`, then a crash |
| `_visualizationData` with a deflection of about 1e-4 of the size on helical sweeps | no crash, but a broken triangulation |
| `_visualizationData` of a STEP part scaled to meters (a trimmed cone of a SolidWorks gearbox, any fineness) | `cannot visualize face 8033`, then a crash; the same part in millimeters or scaled by 0.1 works, so the tessellation runs on a copy in millimeters |
| reading a STEP file whose geometry is triangulated faces only (`TESSELLATED_SHELL`, NIST ftc_08 `-tg`) | crash |

### Wrong results without an error

| call | result |
|---|---|
| `Cone(..., angle=360)` (degrees by mistake) | a self-overlapping cone with volume 42.5 |
| `MakeFillet` with `r` larger than half the distance of two listed edges of one face | invalid solid, e.g. with a volume larger than the box |
| `MakeThickSolid` on filleted solids | invalid shell (a removed face still present, a face with negative area) |
| `ThruSections` of sections with different edge counts | twisted, self-intersecting loft |
| `Face.ProjectWire` of a circle onto a sphere | one incomplete edge |
| hole without `Reverse()` in a `WorkPlane` | area added |
| clockwise profile, `Solid(Sew(...))` | negative area or volume, inside-out solid |
| `BSplineCurve` | unclamped, does not interpolate the end poles |
| `Face(MakePolygon(...))` without repeating the first vertex | open wire, wrong face |

### Exceptions (with their messages)

| call | message |
|---|---|
| `Cylinder(..., h<0)` | `Standard_ConstructionError` |
| `ThruSections([wire, vertex])` | `Standard_TypeMismatch: TopoDS::Wire` |
| `Mirror(Axes(p, n=X))` | `gp_Dir::CrossCross() - result vector has zero norm` |
| `face.Triangulation()` | `Unable to convert function return value to a Python type!` |
| `solid.Triangulation()` | `Triangulation: shape is not a face` |
| `str(gp_Vec2d)` | `TypeError` |
| `occ.Face(wire.Offset(...))` | `Standard_TypeMismatch: TopoDS::Face` |
| `Revolve` of a solid | `Standard_NoSuchObject: Solids are not Processed` |
| `MakeFillet` with foreign edges | `There are no suitable edges for chamfer or fillet` |
| `MakeFillet` with faces | `Standard_TypeMismatch: TopoDS::Edge` |
| `occ.MakeFillet(...)` (free function) | `call 'shape.MakeFilled'` |
| `DirectionalInterval * DirectionalInterval` | `TypeError` (use `&`) |
| `Pipe(..., twist=...)` | `twist not implemented` |
| `Pipe` with a solid profile | `BRepFill_Pipe::profile contains solids` |
| property of a compound (`compound.name`) | `Cannot query properties of compound shapes` |

### OCC features that are not exposed

| area | missing |
|---|---|
| primitives | torus, wedge, partial sphere, regular polygon/prism (all built from profiles) |
| modeling | variable-radius and two-radius fillets, two-distance and distance-angle chamfers, 2D fillet/chamfer of wires, draft angle, defeaturing (`BRepAlgoAPI_Defeaturing`), splitter (`BRepAlgoAPI_Splitter`), section curves of two shapes (only `CrossSection` by a plane), pipe with twist or law, `PipeShell` modes, linear and circular patterns |
| queries | surface and curve type and parameters (only via the DumpJson text), UV bounds of a face, curvature, point projection onto a face or edge, closest points of `Distance`, ancestors (faces of an edge, solids of a face), `BRepCheck` validity, the tolerance of a shape |
| mass properties | density, principal moments and axes, inertia about another point |
| tessellation | a public `BRepMesh` with deflection and angle (the face `Triangulation()` is broken); the triangles per face with their UV |
| exchange | IGES, STL, glTF, OBJ writers; the unit of STEP files (always mm); writing assemblies with instances; reading STEP attributes beyond names, colors and maxh |
| repair | `ShapeFix` beyond `Heal`, `ShapeUpgrade` options |

---

## 20. Index of the API

**Functions** (43): `ArcOfCircle`, `BSplineCurve`, `BezierCurve`, `BezierSurface`, `Box`, `Circle`, `Cone`,
`ConnectEdgesToWires`, `Cylinder`, `Dir`, `Ellipse`, `Ellipsoid`, `From_PyOCC`, `Fuse`, `Glue`, `HalfSpace`,
`Line`, `LineTo`, `LoadOCCGeometry`, `MakeFillet`, `MakePolygon`, `MakeThickSolid`, `Mirror`, `MoveTo`, `Pipe`,
`PipeShell`, `Pnt`, `Prism`, `Rectangle`, `ResetGlobalShapeProperties`, `Revolve`, `Rotation`, `Segment`, `Sew`,
`Sphere`, `SplineApproximation`, `SplineInterpolation`, `SplineSurfaceApproximation`,
`SplineSurfaceInterpolation`, `TestXCAF`, `ThruSections`, `Translation`, `Vec`. (`Line`, `LineTo`, `MoveTo`,
`Rectangle` are Python helpers of `netgen/occ.py` for 2D drawing on a global work plane; `TestXCAF` is a debug
function.)

**Constants** (19): `COMPOUND`, `COMPSOLID`, `SOLID`, `SHELL`, `FACE`, `WIRE`, `EDGE`, `VERTEX`, `SHAPE`
(`TopAbs_ShapeEnum`), `X`, `Y`, `Z` (`gp_Vec`), `unit_cube`, `unit_square` (and the related `uc_shape`,
`unit_square_shape`), `meshsize`, `occ_version`, `USE_OCC`.

**Classes** (35): `TopoDS_Shape`, `Vertex`, `Edge`, `Wire`, `Face`, `Solid`, `Compound`, `ListOfShapes`,
`WorkPlane`, `OCCGeometry`, `OCCAssemblyNode`, `OCCException`, `Geom2d_Curve`, `Geom_Surface`, `gp_Pnt`, `gp_Pnt2d`,
`gp_Vec`, `gp_Vec2d`, `gp_Dir`, `gp_Dir2d`, `gp_Ax1` (`Axis`), `gp_Ax2`, `gp_Ax2d`, `gp_Ax3` (`Axes`), `gp_Trsf`,
`gp_GTrsf`, `gp_Mat`, `TopLoc_Location`, `DirectionalInterval`, `TopAbs_ShapeEnum`, `ApproxParamType`
(`ChordLength`, `Centripetal`, `IsoParametric`), `ShapeContinuity` (`C0` ... `CN`, `G1`, `G2`),
`IdentificationType` (`UNDEFINED`, `PERIODIC`, `CLOSESURFACES`, `CLOSEEDGES`, `OFFSET_POINT`).

The signatures and docstrings of all of them are listed in `tmp/netgenOCC/apiInventory.txt`, written by
`apiInventory.py`.
