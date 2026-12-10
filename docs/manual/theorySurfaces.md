(sec-theory-surfaces)=
# Surfaces in space

The surface markers put a surface in space on a body, and contacts evaluate it at varying parameters $(u, v)$: a
ball on a plate, in a bore, on a dome. This section explains how a surface is built of patches, which normal it has,
how the closest point is found and how a contact passes from one patch to the next. The items themselves are
described on their pages:

| item | what it is |
|---|---|
| [](#sec-item-markerrigidsurface) | a surface fixed in the frame of a rigid marker - rigid bodies, rigid nodes, links of a kinematic tree, the frame of a superelement |
| [](#sec-item-markershellsurface) | the surface of elements of `ObjectANCFThinPlate`, its midsurface or a face, which deforms with the plate |
| [](#sec-item-markersuperelementsurface) | triangles on the mesh nodes of a superelement - the faces of the tetrahedra of `ObjectSolidFEM`, of `ObjectFFRFreducedOrder` |
| [](#sec-item-objectcontactspheresurface) | a penalty contact of a sphere with a surface marker, with friction |
| [](#sec-item-objectcontactcurvesurface) | a tube along a curve marker against a surface marker, a line contact by points along the curve: a rope over a sheave, a cable on a drum |
| [](#sec-item-objectcontactsurfacesurface) | the points of the patches of one surface marker against another surface marker: a body resting or sliding on a surface |

The test model `contactSphereSurfaceTest.py` has a ball on a plane, on an incline of three patches, in a bore and on a
sphere, and a ball hitting a free plate; `contactSphereDeformableSurfaceTest.py` a ball on a plate and on a solid
block, compared with the same bodies under a point load, sliding across the elements of a plate and the triangles of a
block, and hitting a free reduced body; `contactCurveSurfaceTest.py` a beam on a plane and a rope over a drum, exact
and as a smooth triangle mesh; `contactSurfaceSurfaceTest.py` a cube at rest and sliding on a plane and on the faces of
a solid block.

## Patches

A surface is a set of patches, each a map of $(u, v) \in [0, 1]^2$ to a point $\rv(u, v)$. It is stored as a matrix
with one row per patch, which the functions of `exudyn.surfaces` ([](#sec-module-surfaces)) write and the markers and
`exudyn.cUtilities.Surface` ([](#sec-cutilities-surface)) take. There are five kinds of patches:

| patch | the map | constructor |
|---|---|---|
| plane | $\rv = \pv_0 + u\, \av + v\, \bv$, a parallelogram | `PlanePatch(corner, edgeU, edgeV)` |
| part of a cylinder | $\rv = \cv + \Rot_0 [\rho \cos\varphi,\, \rho \sin\varphi,\, z]\tp$, $\varphi$ along $u$, $z$ along $v$ | `CylinderPatch(center, radius, heightRange, angleRange, rotationMatrix, inward)` |
| part of an ellipsoid | $\rv = \cv + \Rot_0 [a \cos\theta \cos\varphi,\, b \cos\theta \sin\varphi,\, c \sin\theta]\tp$, the longitude $\varphi$ along $u$, the latitude $\theta$ along $v$ | `EllipsoidPatch(center, semiAxes, longitudeRange, latitudeRange, rotationMatrix, inward)`, `SpherePatch(...)` |
| Bezier patch of the degrees $p$, $q \le 5$ | $\rv = \sum_{i,j} B_i^p(u)\, B_j^q(v)\, \mathbf{P}_{ij}$ | `BezierPatch(controlPoints)` |
| Gregory triangle | a smooth triangle through three points with given normals there, on the collapsed square (see below) | `GregoryTrianglePatch(points, normals)`, `SmoothTriangleMesh(points, triangles, normals)` |

The cylinder, the sphere and the ellipsoid are exact: a ball in a bore sees a circle, not a polygon. A patch is
evaluated with its derivatives $\rv_{,u}$, $\rv_{,v}$, $\rv_{,uu}$, $\rv_{,uv}$, $\rv_{,vv}$, its unit normal $\nv$ and the
derivatives of the normal, which the contact Jacobians need; also outside $[0, 1]^2$, where its map continues.
Neighbouring patches need not share their edges: the surface is the set of its patches, as a contact sees it.

## Smooth surfaces over a triangle mesh

A rigid body given by a triangle mesh - a gear, a cam, a wheel, a scanned part - has flat faces, whose normal jumps at
the edges: a ball rolling or sliding across them is kicked at every edge. `surfaces.SmoothTriangleMesh(points,
triangles, normals=None)` replaces every triangle by a Gregory triangle (Walton, Meek 1996): a quartic triangle whose
three interior points are blended rationally from two values each. It passes through the corners with the normals
given there - by default the mean of the normals of the triangles at a point weighted by their angles there, which
does not depend on how a planar polygon is split into triangles, or the exact normals of a known surface -, its edges are cubic curves in the tangent planes of their end points, and its derivative across an
edge is built from the corners and normals of that edge only. So two triangles that share an edge have the same
tangent plane along all of it: the surface is tangent plane continuous (G1) everywhere, also at points with any
number of triangles. With the normal of the face at all three corners, a Gregory triangle is the flat triangle. In a
bore of 24 x 2 triangles, the contact force on a ball follows that of the exact cylinder within 6 percent of its weight,
on the flat triangles it jumps by 4 times the weight at each edge
([smoothTriangleMeshTest.py](../../python/TestModels/contact/smoothTriangleMeshTest.py)). The same smooth triangles over the
faces of a deformable mesh are `MarkerSuperElementSurface` with `patchType=1`
([smoothMeshSurfaceTest.py](../../python/TestModels/contact/smoothMeshSurfaceTest.py)).

## Deformable surfaces

On a deformable body a patch is the shape of an element, which moves with the coordinates of its nodes:

| marker | patch | across the patches |
|---|---|---|
| `MarkerShellSurface` | an element of `ObjectANCFThinPlate`, its local coordinates $\xi = 2u - 1$, $\eta = 2v - 1$; the midsurface, or the surface parallel to it at `offset` along the normal - a face of the plate | continuous with the tangent |
| `MarkerSuperElementSurface` | a triangle of 3 mesh nodes (flat) or 6 (curved, with the mid nodes), as the faces of Tet4 and Tet10 meshes | continuous, with a kink of the normal |
| `MarkerSuperElementSurface`, `patchType=1` | the Gregory triangle over the corners of a face, with the normals of the faces at a mesh node averaged by their angles, from the current positions | tangent plane continuous |

A triangle is the square $(u, v) \in [0, 1]^2$ collapsed to the triangle by $\xi = u (1 - v)$, $\eta = v$ along its
edges 0-1 and 0-2, so that all patches are rectangles for the contacts; the edge $v = 1$ is its corner 2, where the
closest point iteration keeps $u$. The normal is that of the element, $\rv_{,\xi} \times \rv_{,\eta}$ normalized,
also at that corner. The surface carries the velocities and the Jacobians of the nodes: the position Jacobian is that
of the nodes weighted by the shape functions, and the rotation of the normal gives the angular velocity and the
rotation Jacobian, so that a contact acts on a deformable surface as on a rigid one.

A patch of these markers depends on the coordinates of its element only - the four nodes of a plate element, the mesh
nodes of a triangle of `ObjectSolidFEM` -, and a contact has the coordinates of its active patch: it takes those of
the new patch when it switches, as the users of the curve markers do with their segments. On
`ObjectFFRFreducedOrder` all patches have all coordinates of the body. The box of a patch is that of its nodes, of a
curved one enlarged by a tenth of its size.

## The normal and the side of the surface

The normal of a plane and of a Bezier patch is $\rv_{,u} \times \rv_{,v}$ normalized, so the order of the edges, or of
the control points along $u$ and $v$, decides its side; a Gregory triangle has the side of the normals at its corners,
which must point to the side of $(\pv_1 - \pv_0) \times (\pv_2 - \pv_0)$, the corners counterclockwise about them. The normal of a cylinder and of an ellipsoid is that of the
exact surface, the normalized gradient of $(x/a)^2 + (y/b)^2 + (z/c)^2$, pointing outward, or inward with
`inward=True` - for a ball in a bore or in a spherical cup. It is defined also at the poles $\theta = \pm\pi/2$ of an
ellipsoid, where $\rv_{,u}$ vanishes; the closest point leaves the pole towards the point, a bowl may have its pole at
the bottom.

A contact acts on the side of the normal: a sphere whose center has passed the surface is pushed back to that side.
That is right for the boundary of a body - a rigid body of patches, the faces of a FE mesh, a bore with `inward=True`
- but not for a thin body: an object that gets behind a plate or beside a bowl would count as deeply penetrated.
With `twoSided=True` a surface marker is the mid-surface of a layer of the thickness $t$ (`thickness`): the gap is
$|d| - t/2 - r$ for the signed distance $d$ of the point along the normal and the radius $r$ of the sphere, the curve
or 0 for a point, and the contact pushes to the side the point is on. A point passes to the other side only if it
penetrates by more than $t/2 + r$ within a step. `MarkerShellSurface` is two-sided by default, with the thickness of
its elements, the other surface markers one-sided; a two-sided surface needs $t > 0$, as a point of the surface-surface
contact would otherwise never penetrate it.

The contact items draw the surfaces of their markers: `visualizationSettings.contact.show.surfaces` the patches, each
subdivided by its curvature as the curved triangles (`openGL.advanced.curvedTriangleTilingAngle`, at most
`curvedTriangleMaxTiling` times) and at least `contact.surfaceMinTiling` times, and `contact.show.surfaceNormals` the
normals of the patches, so that a surface whose normals point into the body shows. The surface markers themselves draw
what they are based on: the point of the marker underneath, the nodes of the plate elements, the mesh nodes of the faces.

## The closest point and the active patch

The closest point of a patch to a point $\xv$ is the root of $(\rv - \xv) \cdot \rv_{,u} = 0$ and $(\rv - \xv) \cdot
\rv_{,v} = 0$, found by a Newton iteration in $(u, v)$ that starts from the last result, bounded to the patch: a
parameter at the edge of the patch stays there while the distance would decrease beyond it, so the closest point of a
point beyond an edge is on the edge. Far from the point, where the Hessian of the squared distance is not positive,
the iteration takes the Gauss-Newton matrix of the tangents; where it still fails, it starts again from the best of
$9 \times 9$ points of the patch. Each patch has a box that contains it - of the corners of a plane, of the control points of a Bezier
patch or a Gregory triangle, from the angular ranges of a cylinder or an ellipsoid - and the closest point over a surface is searched on the
patches whose boxes are in reach. Each surface marker knows the neighbour of each patch across each of its four
edges $u = 0$, $u = 1$, $v = 0$, $v = 1$: on a rigid surface the patch whose edge has the same end and middle points,
on a plate the element that shares the two nodes of the edge, on a mesh the face that shares its two corners;
`mbs.GetMarkerSurfaceOutput` gives them as `neighbours`.

`ObjectContactSphereSurface` keeps the active patch and $(u, v)$ in its data node. The closest point starts on the
active patch; where it stops at an edge with the distance still decreasing outward, it continues on the neighbour
across that edge, if the neighbour has a closer point - also during the Newton iteration of a step, so that the force
is that of the true closest point and a sphere slides or rolls over the edges of a smooth surface as over one patch.
After the step the closest point is searched again over the patches whose boxes are closer than the point found and
than twice the radius, for another part of the surface that came near, and the patch of the closest point becomes
the active one. At a free edge, where no neighbour is, the contact is with the edge, a rounded edge.

The line and the area contacts are many such points. `ObjectContactCurveSurface` places 4 Gauss points on each segment
of the curve, `ObjectContactSurfaceSurface` `pointsPerPatch` $\times$ `pointsPerPatch` points on each patch of its first
surface (all patches, or those of `patches0`). Each point is a sphere - of the tube radius on the curve, of radius 0
on the surface - against the second surface, with its own active patch, $(u, v)$, gap and friction state in the data
node, 6 values per point; the forces are per length of the curve or per area of the surface, weighted by the Gauss
rule. The points stay at their parameters on the curve or on the first surface, so the load follows their material
points. On a surface whose coordinates depend on the patch, the contact has the coordinates of the active patches of
all points and of their neighbours, so that a point continues onto a neighbour without new coordinates; a point that
reaches a patch beyond them within a step takes it after the step. A contact of two surfaces acts in one direction: the points of the first do not penetrate the second, but
an edge of the second can enter the first between its points; a second item with the markers swapped makes it
symmetric.

## Limits

- The deformable surfaces are the shapes of the elements: with `patchType=0` the normal of the triangles of a mesh
  jumps at their edges, which a sliding contact feels on a curved mesh; `patchType=1` makes them tangent plane
  continuous.
- The closest point is local: a sphere that starts far from its closest point, or a surface with several points at
  the same distance (the center of a sphere patch), needs a sensible start, which the search over the patches at the
  first step gives.
- The closest point continues across at most three edges in one evaluation, and on a deformable surface only onto
  the neighbours of the active patches; a point that moves farther within a step takes its patch after the step, with
  the force of the edge until then. Edges that meet only in a corner, or along parts of an edge (a T-junction of the
  patches), are no neighbours.
- The Jacobians of the sphere, the line and the area contacts come from the derivatives of the force of each point
  by its position and velocity, without the change of the Jacobians of the markers; the sphere contact with a contact
  force user function is differentiated numerically.
