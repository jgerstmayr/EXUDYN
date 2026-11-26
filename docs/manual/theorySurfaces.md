(sec-theory-surfaces)=
# Surfaces in space

The surface markers put a surface in space on a body, and contacts evaluate it at varying parameters $(u, v)$: a
ball on a plate, in a bore, on a dome. This section explains how a surface is built of patches, which normal it has,
how the closest point is found and how a contact passes from one patch to the next. The items themselves are
described on their pages:

| item | what it is |
|---|---|
| [](#sec-item-markerrigidsurface) | a surface fixed in the frame of a rigid marker - rigid bodies, rigid nodes, links of a kinematic tree, the frame of a superelement |
| [](#sec-item-objectcontactspheresurface) | a penalty contact of a sphere with a surface marker, with friction |

The test model `contactSphereSurfaceTest.py` has a ball on a plane, on an incline of three patches, in a bore and on a
sphere, and a ball hitting a free plate.

## Patches

A surface is a set of patches, each a map of $(u, v) \in [0, 1]^2$ to a point $\rv(u, v)$. It is stored as a matrix
with one row per patch, which the functions of `exudyn.surfaces` ([](#sec-module-surfaces)) write and the markers and
`exudyn.cUtilities.Surface` ([](#sec-cutilities-surface)) take. There are four kinds of patches:

| patch | the map | constructor |
|---|---|---|
| plane | $\rv = \pv_0 + u\, \av + v\, \bv$, a parallelogram | `PlanePatch(corner, edgeU, edgeV)` |
| part of a cylinder | $\rv = \cv + \Rot_0 [\rho \cos\varphi,\, \rho \sin\varphi,\, z]\tp$, $\varphi$ along $u$, $z$ along $v$ | `CylinderPatch(center, radius, heightRange, angleRange, rotationMatrix, inward)` |
| part of an ellipsoid | $\rv = \cv + \Rot_0 [a \cos\theta \cos\varphi,\, b \cos\theta \sin\varphi,\, c \sin\theta]\tp$, the longitude $\varphi$ along $u$, the latitude $\theta$ along $v$ | `EllipsoidPatch(center, semiAxes, longitudeRange, latitudeRange, rotationMatrix, inward)`, `SpherePatch(...)` |
| Bezier patch of the degrees $p$, $q \le 5$ | $\rv = \sum_{i,j} B_i^p(u)\, B_j^q(v)\, \mathbf{P}_{ij}$ | `BezierPatch(controlPoints)` |

The cylinder, the sphere and the ellipsoid are exact: a ball in a bore sees a circle, not a polygon. A patch is
evaluated with its derivatives $\rv_{,u}$, $\rv_{,v}$, $\rv_{,uu}$, $\rv_{,uv}$, $\rv_{,vv}$, its unit normal $\nv$ and the
derivatives of the normal, which the contact Jacobians need; also outside $[0, 1]^2$, where its map continues.
Neighbouring patches need not share their edges: the surface is the set of its patches, as a contact sees it.

## The normal and the side of the surface

The normal of a plane and of a Bezier patch is $\rv_{,u} \times \rv_{,v}$ normalized, so the order of the edges, or of
the control points along $u$ and $v$, decides its side. The normal of a cylinder and of an ellipsoid is that of the
exact surface, the normalized gradient of $(x/a)^2 + (y/b)^2 + (z/c)^2$, pointing outward, or inward with
`inward=True` - for a ball in a bore or in a spherical cup. It is defined also at the poles $\theta = \pm\pi/2$ of an
ellipsoid, where $\rv_{,u}$ vanishes; the closest point converges more slowly there, so a contact is better placed
away from the poles by the rotation of the patch.

A contact acts on the side of the normal: a sphere whose center has passed the surface is pushed back to that side.

## The closest point and the active patch

The closest point of a patch to a point $\xv$ is the root of $(\rv - \xv) \cdot \rv_{,u} = 0$ and $(\rv - \xv) \cdot
\rv_{,v} = 0$, found by a Newton iteration in $(u, v)$ that starts from the last result, bounded to the patch: a
parameter at the edge of the patch stays there while the distance would decrease beyond it, so the closest point of a
point beyond an edge is on the edge. Where the iteration fails, it starts again from the best of $9 \times 9$ points
of the patch. Each patch has a box that contains it - of the corners of a plane, of the control points of a Bezier
patch, from the angular ranges of a cylinder or an ellipsoid - and the closest point over a surface is searched on the
patches whose boxes are in reach.

`ObjectContactSphereSurface` keeps the active patch and $(u, v)$ in its data node. During the Newton iteration of a
step the closest point is that of the active patch; after the step it is searched again over the patches whose boxes
are closer than the point found, and a patch with a closer point becomes the active one - as the segments of the
curves ([](#sec-theory-curves)), the switch happens after a step, never inside the Newton iteration. At the edge of a
patch the contact is with the edge, a rounded edge, until the neighbouring patch gives the closer point.

## Limits

- The surface marker is rigid: `MarkerRigidSurface` on a rigid marker.
- The closest point is local: a sphere that starts far from its closest point, or a surface with several points at
  the same distance (the center of a sphere patch), needs a sensible start, which the search over the patches at the
  first step gives.
- The Jacobian of the contact is computed numerically.
