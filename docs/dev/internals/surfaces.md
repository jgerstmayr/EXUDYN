# The surface markers inside

How a surface is held in C++ (`EGeometry::Surface`), how the three surface markers put it on rigid and deformable
bodies, how `ObjectContactSphereSurface` finds its closest point, continued across the edges of the patches, how the
line and the area contacts repeat it per point, and how a pressure acts on the faces of a surface marker. What a user
does is in the manual, [Surfaces in space](../../manual/theorySurfaces.md). The surface markers follow the pattern of
the curve markers ([curves.md](curves.md)): a marker without a state that gives the geometry with its Jacobians and
the neighbours of its patches, the patch a state of its user, from which the closest point starts.

## 1. The files

| file | what |
|---|---|
| `src/Linalg/GeometrySurface.h` | `EGeometry::Surface`: the patches, their evaluation, the boxes, the neighbours, `ClosestPointOnPatch`, `FindClosestPoint` |
| `src/Pymodules/PySurface.h` | `exudyn.cUtilities.Surface`, bound in `definitions/pybindCUtilities.py` |
| `python/exudyn/surfaces.py` | the patch matrix: `PlanePatch`, `CylinderPatch`, `EllipsoidPatch`, `SpherePatch`, `BezierPatch`, `GregoryTrianglePatch`, `SmoothTriangleMesh`, `TriangleMeshNormals`, `SurfaceMatrix` |
| `src/Main/MarkerData.h` | `SurfaceMarkerData`, what a surface marker returns |
| `src/System/CMarker.h` | the surface functions of a marker of type `Marker::Surface`: `ComputeSurfaceData`, `ClosestSurfacePoint`, `NumberOfSurfacePatches`, `GetSurfaceODE2Coordinates`, `SurfaceCoordinatesDependOnPatch`, `SurfacePatchNeighbours` |
| `src/ImplMarkers/DeformableSurface.h` | the surface data of a deformable patch from its natural coordinates, the closest point over the patches, the neighbours from shared nodes |
| `src/ImplMarkers/CMarkerRigidSurface.cpp`, `CMarkerShellSurface.cpp`, `CMarkerSuperElementSurface.cpp` | the three markers |
| `src/ImplMarkers/CMarkerNodesSurface.cpp` | `MarkerNodesSurface`, the faces of point nodes, for a pressure only |
| `src/System/CLoad.cpp` | `LoadSurfacePressure`: the pressure or its user function, the checks at `Assemble`, the drawing |
| `src/ImplObjects/SurfaceContact.h` | what the surface contacts share: the closest point across the edges and its gap, the switch of the patch, the coordinates of several patches, the generalized force of a point, the Gauss points of a curve, the state of a contact point after a step, the Jacobian of a contact point |
| `src/ImplObjects/CObjectContactSphereSurface.cpp` | the sphere against a surface marker |
| `src/ImplObjects/SurfacePointsContact.h` | the loops over the contact points of `ObjectContactCurveSurface` and `ObjectContactSurfaceSurface`: the forces, the Jacobian, the state after a step, the output and the drawing of the forces |
| `src/ImplObjects/CObjectContactCurveSurface.cpp`, `CObjectContactSurfaceSurface.cpp` | the Gauss points of a curve or of the patches of a surface against a surface marker: the source of the points |

## 2. The surface

`Surface::Initialize` takes a matrix with one row per patch, `[type, data...]`, padded with zeros; every patch maps
$(u, v) \in [0, 1]^2$ to a point:

| type | patch | data | normal |
|---|---|---|---|
| 1 plane | $\mathbf{p}_0 + u\,\mathbf{a} + v\,\mathbf{b}$ | corner, two edges (not parallel) | $\mathbf{r}_{,u} \times \mathbf{r}_{,v}$ normalized |
| 2 cylinder part | $\mathbf{c} + \mathbf{R}_0[\rho\cos\varphi, \rho\sin\varphi, z]^{\mathrm{T}}$, $\varphi$ along $u$, $z$ along $v$ | center, $\mathbf{R}_0$ (axis $\mathbf{R}_0\mathbf{e}_z$), radius, $\varphi_0, \varphi_1$, $z_0, z_1$, orientation $\pm 1$ | the normalized gradient of the implicit surface times the orientation |
| 3 ellipsoid part | $\mathbf{c} + \mathbf{R}_0[a\cos\theta\cos\varphi, b\cos\theta\sin\varphi, c\sin\theta]^{\mathrm{T}}$ | center, $\mathbf{R}_0$, semi-axes, longitudes, latitudes in $[-\pi/2, \pi/2]$, orientation | as the cylinder, also at the poles |
| 4 Bezier | $\sum_{i,j} B_i^p(u) B_j^q(v)\,\mathbf{P}_{ij}$, $p, q \le 5$ | the degrees, the control points in the order $i(q+1) + j$ | as the plane |
| 5 Gregory triangle | $\sum_k W_k(\xi, \eta)\,\mathbf{C}_k$, 18 control points, $\xi = u(1 - v)$, $\eta = v$ | the corners $\mathbf{p}_0, \mathbf{p}_1, \mathbf{p}_2$ and the unit normals there | $\mathbf{r}_{,\xi} \times \mathbf{r}_{,\eta}$ normalized, also at the corner $v = 1$ |

**The Gregory triangle** (`GregoryTriangle::ControlPoints`, `Weights`): the quartic triangle in the volume coordinates
$L = (1 - \xi - \eta, \xi, \eta)$. The edge $a$-$b$ is the cubic $\mathbf{c}_1 = \mathbf{p}_a + \frac{1}{3}(\mathbf{d} -
(\mathbf{d}\cdot\mathbf{n}_a)\mathbf{n}_a)$, $\mathbf{d} = \mathbf{p}_b - \mathbf{p}_a$, in the tangent plane of $a$, elevated to
degree 4. The derivative into the triangle along the edge, $\mathbf{D}(t) = 4\sum_j \mathbf{d}_j B_j^3(t)$ with $\mathbf{d}_j =
\mathbf{f}_j - \frac{1}{2}(\mathbf{e}_j + \mathbf{e}_{j+1})$ for the boundary $\mathbf{e}$ and the next row $\mathbf{f}$, is set to
$k(t)\,\mathbf{b}(t) + h(t)\,\mathbf{c}'(t)$: $\mathbf{b}$ linear between the unit vectors $\mathbf{n}_a \times \mathbf{c}'(0)$ and
$\mathbf{n}_b \times \mathbf{c}'(1)$, $k$ and $h$ linear, from $\mathbf{d}_0$ and $\mathbf{d}_3$, which the neighbouring edges fix and
which lie in the tangent planes of the corners. The middle $\mathbf{d}_1$, $\mathbf{d}_2$ give the two inner points of the row.
As $\mathbf{b}(t)$ and $\mathbf{c}(t)$ depend only on the corners and normals of the edge, the two triangles at an edge have
both derivatives in the plane of $\mathbf{b}$ and $\mathbf{c}'$: G1, for any sign of $\mathbf{b}$. Each of the three interior
points $(2,1,1)$, $(1,2,1)$, $(1,1,2)$ is in the rows of two edges and has a value from each, blended by
$L_Y/(L_X + L_Y)$ and $L_X/(L_X + L_Y)$, $L_X$ zero on the edge of the first: on an edge the Bernstein polynomial of the
point vanishes with its derivative along the edge, and only the value of that edge enters the derivative across it.
The weights $W_k$ and their first and second derivatives come from `Jet2`, a value with its derivatives by two
variables; the patch is linear in its control points.

`Evaluate(patch, u, v, SurfacePoint&)` gives the position, $\mathbf{r}_{,u}$, $\mathbf{r}_{,v}$, the three second
derivatives, the unit normal and its derivatives by $u$ and $v$, at any $(u, v)$, also outside $[0, 1]^2$; false where
$\mathbf{r}_{,u} \times \mathbf{r}_{,v} = \mathbf{0}$ on a plane or Bezier patch. The analytic patches are exact: a ball in a bore
sees a circle.

**Boxes** (`BoundingBox`): the corners of a plane, the control points of a Bezier patch or a Gregory triangle (their
convex hull contains it, the weights are positive and sum to 1 on the triangle), the eight corners of the local box of a cylinder or ellipsoid patch from its angular ranges (`CosineRange`,
`ProductRange`), turned by $\mathbf{R}_0$; kept per patch from `Initialize`.

**The neighbours** (`BuildNeighbours`, at `Initialize`): per patch the patch across each edge $u = 0$, $u = 1$, $v = 0$,
$v = 1$ (-1: none). Two edges are shared where their end points and middle points agree, in either direction, within
$10^{-8}$ of the size of the surface (the edges sorted by the $x$ of the middle point); an edge that is a point (the
collapsed edge of a triangle, the pole of an ellipsoid) and an edge of a T-junction have none, the seam of a full
cylinder is its own neighbour. A `SmoothTriangleMesh` thus has the neighbours of its triangles, a box of plane patches
those of its faces.

**The closest point on a patch** (`ClosestPointOnPatch`, a template on the evaluation, shared with the deformable
surfaces): Newton on $(\mathbf{r} - \mathbf{x})\cdot\mathbf{r}_{,u} = 0$, $(\mathbf{r} - \mathbf{x})\cdot\mathbf{r}_{,v} = 0$ from
the last $(u, v)$, bounded to $[0, 1]^2$ - a parameter at a bound whose gradient points outward is kept there, so the
closest point of a point beyond an edge is on the edge -, the step limited to a quarter of the patch; a parameter on
which $\mathbf{r}$ does not depend (the pole of an ellipsoid, the collapsed edge of a triangle) is kept, except that at
the first such point $u$ is taken from the closest of 17 points next to it, as else a start on the far side stays at
the pole (#3840); where the Hessian
is not positive, far from the point, the Gauss-Newton matrix of the tangents $[\mathbf{r}_{,u}, \mathbf{r}_{,v}]^{\mathrm{T}}
[\mathbf{r}_{,u}, \mathbf{r}_{,v}]$ replaces it (from the middle of a Gregory triangle the Newton step for a far point is
often not positive, and the restart cost most of the search over the patches); where both are not positive or there
is no convergence, a restart from the closest of $9 \times 9$ points. **Over the surface**
(`FindClosestPoint(x, searchDistance)`, by `ClosestPointOverPatches`, a template shared with the deformable surfaces):
the closest point of each patch whose box is closer than `searchDistance`, started in its middle, the nearest box
first, until a box is farther than the best point; the convergence is that of the iteration of the best point.

## 3. The marker interface

A surface marker has no point of its own (`ComputeMarkerData` gives the data of the carrier for `MarkerRigidSurface`,
zero columns for the others). `ComputeSurfaceData(patch, u, v, computeJacobian, SurfaceMarkerData&, configuration)`
gives, all global: the position, its first and second derivatives, the normal and its derivatives, `normalValid`, the
velocity and the angular velocity at fixed $(u, v)$, and in the current configuration only `positionJacobian` and
`rotationJacobian`. `ClosestSurfacePoint(x, patch, u, v, allPatches, searchDistance, configuration)` is the closest
point on `patch`, or with `allPatches` over the patches in reach. `SurfacePatchNeighbours(patch, neighbours[4])`
gives the patches across the four edges. `GetSurfaceODE2Coordinates(patch, ltg)` gives the coordinates of a patch (-1:
of the surface); a user takes those of its patches and of their neighbours with
`CObjectConnector::GetMarkerODE2Coordinates` where `SurfaceCoordinatesDependOnPatch()`. `mbs.GetMarkerSurfaceOutput`
returns `ComputeSurfaceData` and the neighbours as a dict.

## 4. The three markers

| marker | patches | the coordinates of a patch | depend on the patch |
|---|---|---|---|
| `MarkerRigidSurface` | `EGeometry::Surface` of `patches` in the frame of a rigid marker `markerNumber` (checked at Assemble: rigid, no curve or surface marker) | those of the carrier marker | no |
| `MarkerShellSurface` | the elements `bodyNumbers` of `ObjectANCFThinPlate`, $\xi = 2u - 1$, $\eta = 2v - 1$; the midsurface or the surface at `offset` along the normal | the four nodes of the element | yes |
| `MarkerSuperElementSurface` | the triangles `faces` of 3 (flat) or 6 (curved) mesh nodes of a superelement - `ObjectSolidFEM`, `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectGenericODE2`; with `patchType` 1 the Gregory triangles of their corners | the frame and the mesh nodes of the triangle (of its 1-ring for `patchType` 1) where the mesh nodes are nodes, else all coordinates of the body | where the mesh nodes are nodes |

**`MarkerRigidSurface`** evaluates the patch in the frame of the carrier and moves it, as `MarkerRigidCurve`; the
closest point is computed in that frame, the point transformed into it first; the neighbours are those of the surface.
The deformable markers find their neighbours from the nodes at the ends of the edges (`NeighboursOfSharedEdges`, in
`AssembleCoordinates`): two patches that share both, and no third one, are neighbours across that edge - the elements of
a plate across the edges between their nodes 0-3, 1-2, 0-1, 2-3, the faces of a mesh across their edges 0-2, 1-2, 0-1.

**The deformable patches** (`DeformableSurface.h`): the marker gives the natural point - the position $\mathbf{r}(\xi,
\eta)$, its first and second derivatives, the velocity and its first derivatives, and the Jacobians $\mathbf{J}$,
$\mathbf{J}_{,\xi}$, $\mathbf{J}_{,\eta}$ - and a map of $(u, v)$ to $(\xi, \eta)$: the plate $\xi = 2u - 1$, $\eta = 2v - 1$,
a triangle the collapsed square $\xi = u(1 - v)$, $\eta = v$ along its edges 0-1 and 0-2, whose edge $v = 1$ is the corner 2.
`SurfaceData` applies the chain rule (the maps have constant first derivatives along their own parameter and only
mixed second ones), the normal $\mathbf{n} = \mathbf{a}/|\mathbf{a}|$, $\mathbf{a} = \mathbf{r}_{,\xi} \times \mathbf{r}_{,\eta}$, also at
the collapsed corner, and the offset $c$: the surface $\mathbf{r} + c\,\mathbf{n}$, parallel, with the same normal; the angular
velocity $\mathbf{n} \times \dot{\mathbf{n}}$. `SurfaceJacobians`: the position Jacobian $\mathbf{J} + c\,\mathbf{J}_n$ and the
rotation Jacobian $\tilde{\mathbf{n}}\mathbf{J}_n$, so that a force at $\mathbf{r} + \delta\,\mathbf{n}$ acts by $\mathbf{J}_{pos} +
\delta\,\mathbf{J}_n$, as on a rigid surface with its rotation Jacobian.

- `MarkerShellSurface`: the shape functions of the element of `ObjectANCFThinPlate`; the box of a patch from $4 \times 4$
  points of it, enlarged by a tenth of its diagonal plus the offset.
- `MarkerSuperElementSurface`: the linear or quadratic shape functions of the triangle (the mid nodes on the edges 0-1,
  1-2, 2-0) on the mesh node positions and velocities of the superelement; the Jacobian of a mesh node is that of
  `MarkerSuperElementPosition` on it, through a `SuperElementMarkerInterface` per mesh node made in `PostAssemble`
  ([superElements.md](superElements.md), section 4); the box of a triangle from its mesh nodes, a curved one enlarged by
  a tenth of its diagonal. With `patchType` 1 (smooth): `AssembleCoordinates` gives each face its 1-ring, `faceRing`
  (its corners first, then the other mesh nodes of the faces at its corners), and `faceRingTriangles` (per face at a
  corner the corner and the three corners of that face in `faceRing`); `SmoothControlPoints` takes the normal at a
  corner as the mean of the unit normals of the faces at it weighted by their angles there (Thuermer, Wuethrich 1998),
  which does not depend on how a planar polygon of the mesh is split into triangles, as area weights do, then the
  control points of the Gregory triangle (section 2). The velocity of the patch is the change of the control points with the
  velocities of the 1-ring, and the Jacobians $\sum_n (\partial\mathbf{r}/\partial\mathbf{p}_n)\,\mathbf{J}_n$ over its nodes,
  both by central differences of the control points with the step $10^{-6}$ of the size of the face; the box from the
  control points.

## 5. ObjectContactSphereSurface

The data node: `[patch, u, v, gap, v_t, v_imp]`. The active patch is the member `activePatch` (-1 at the start: found
over all patches with the reference positions in `GetMarkerODE2Coordinates`, which gives the coordinates of the active
patch and of its neighbours, as in section 6).

- **The walk** (`SurfaceClosestPoint`). The closest point on the active patch from $(u, v)$ of the data node; where it
  stops at an edge with the distance decreasing outward - the tangential component of the distance vector above
  $10^{-10}$ of the distance (`SurfaceEdgesOfPoint`; at a vanishing tangent, the corner of a triangle, also on the edges
  of the other parameter) -, the iteration continues on the neighbour across that edge, from its point closest to the
  edge point (started on its edge to the patch at the parameter of the edge point along the edge, or its reverse,
  whichever is closer - from the middle of the edge it may pass the pole of a sphere and end on the other copy of the
  seam, #3889), and takes it if its closest point is closer, at most
  three times per evaluation (`surfaceWalkSteps`); on a deformable surface only into the patches whose coordinates the
  item has. The force during the Newton iteration is that of the true closest point, continuous on a G1 surface.
- **The geometry.** Inside the patch - the closest point inside $(0, 1)^2$, or the distance vector along the normal -
  the side of the normal decides: $g = (\mathbf{x} - \mathbf{r})\cdot\mathbf{n} - R$, so a
  center that has passed the surface is pushed back to the side of the normal; at an edge or a corner $g = |\mathbf{x} -
  \mathbf{r}| - R$, a rounded edge. A two-sided surface (`SurfaceMarkerData::twoSided`, `halfThickness` $h$, set by the
  marker in `ComputeSurfaceData`) takes the side of the point, $g = |(\mathbf{x} - \mathbf{r})\cdot\mathbf{n}| - h - R$,
  at an edge $|\mathbf{x} - \mathbf{r}| - h - R$ (`SurfaceGap`); in the surface-surface contact a point of a two-sided
  surface 0 is a sphere of radius $h_0$ and always faces surface 1. The contact point is in the middle of the gap, the
  surface velocity there with the angular velocity of the surface. Inside by the parameters of the point, not only by
  the direction of the distance vector, as the distance vector of a point that has passed the surface by $10^{-6}$ m
  has a tangential part of the round-off of the closest point, $10^{-10}$ m, above the $10^{-8}$ of the distance, which
  would count as an edge and give the gap the wrong sign (#3841).
- **The force**: the law of the primitive contacts (`ContactPrimitiveForce`, [contactPrimitives.md](contactPrimitives.md))
  with friction and the impact models, or the contact force user function; on the surface through the position Jacobian
  and the rotation Jacobian with the lever from the surface point to the contact point, which carries the friction and
  an edge contact. The Jacobian by the shared Jacobian of a contact point (`ContactForceDerivatives`,
  `AddContactPointJacobian`): side 0 the sphere marker with the lever from the center to the contact point where
  there is friction, side 1 the surface at the closest point; numerical with the contact force user function.
- **`PostNewtonStep`**: the closest point of the forces, by the walk from the active patch; then over the patches
  whose boxes are closer than it and than twice the radius (`SwitchSurfacePatch`: a part farther away does not touch
  within a step, and the search for the far points of a rope cost most of its time); a patch with a closer point (by
  more than $10^{-12}$ of the size) - another part of the surface, or a patch beyond the reach of the walk - becomes
  the active one, with the error of the distance times the stiffness in contact. The patch of the walk becomes the
  active one without an error; `UpdateLTGLists` where the coordinates depend on the patch (the lists of the numerical
  differentiation are rebuilt with them, #3757); then the contact state, the friction regime and the impact velocity
  by `UpdateContactPointState`, as the tube contacts ([curves.md](curves.md), section 7), and the step size to the
  switch of the contact.

A failure of the closest point is recorded as `closestPoint` in `exudyn.diagnostics.localIterations`.

**The limit of one point** (#3841). A soft solid dents under the force of the one point, deepest at the point; where
the dent is sharper than the sphere, the loaded point is no longer the closest one. A ball of 4 kg at rest on a
Neo-Hooke mat of $E = 0.2$ MPa of 20 x 6 x 2 blocks of Tet10 loads one of the two triangles of a valley under it, and the
other one comes closer by $2 \cdot 10^{-6}$ to $3 \cdot 10^{-5}$ m, as much as the penetration $m g/k_c = 2 \cdot
10^{-5}$ m: the post Newton step switches the patch, and back in the next iteration, until the step is reduced. Inside
a patch the same happens during the Newton iteration: near a dent of the curvature of the sphere the closest point
depends on the coordinates by $1/(1 - \kappa r_S)$, it moved by 0.17 of the patch in one iteration, and Newton
diverged; `patchType` 1 behaves the same at a deeper dent. A surface point kept fixed during the Newton iteration (the
gap to its tangent plane, the change of the gap as the error) and a point kept from returning to the patch of the
start of the step do not converge either: the gaps of the two triangles differ by more than the penetration, so
there is no state of one point to converge to. The rule of thumb: the nodes of the faces at least $(f_N r_S/E)^{1/3}$
apart (2.1 cm for the ball and the mat; 10 x 3 x 2 blocks run at 2 Newton iterations per step, 20 x 6 x 2 fail, 1 MPa
on 20 x 6 x 2 runs at 7). A softer or finer surface needs the contact distributed over its area:
`ObjectContactSurfaceSurface` with the Gauss points on the soft surface against the sphere as a `MarkerRigidSurface`
of a `SpherePatch` (`contactSoftSolidSphereTest.py`).

## 6. ObjectContactCurveSurface and ObjectContactSurfaceSurface

Each Gauss point is the sphere of section 5 (of the tube radius, or 0 for the points of a surface) with the functions of
`SurfaceContact.h`: `SurfaceClosestPoint`, `SurfaceGap`, `SwitchSurfacePatch` after the step and
`UpdateContactPointState` for the gap, the friction regime and the impact velocity of the point (shared with
`ObjectContactSphereSurface` and `ObjectContactCurveTriangle`). Both items run the same loops over their points,
`SurfacePointsContact` (`SurfacePointsContact.h`); the item gives only its points by `Point0`: the position, the
velocity, the angular velocity, the weight, the radius of the sphere, the normal of a one-sided first surface (a point
that does not face the second surface has no contact), the size of the contact and the Jacobians with the columns of
their coordinates. A closest point that does not converge is counted in `exudyn.diagnostics.localIterations` when the
forces are computed. The data node has 6 values per point, as that of the sphere; the active patches are the
member `activePatches`, taken from the initial values of the data node in `CheckPreAssembleConsistency` and, where they
are -1, found over all patches with the reference configuration when the lists of the coordinates are built.

- **The coordinates.** `CObjectConnector::GetMarkerODE2Coordinates(localMarker, ltg)` lets a connector give the
  coordinates of a marker itself; the system takes them before those of `GetCurveSegment` and `GetSurfacePatch`.
  `BuildSurfaceColumns` makes the union of the coordinates of the active patches and of their neighbours (on a surface
  whose coordinates do not depend on the patch all of them) and per patch the columns among them, so that the walk
  needs no new lists during the Newton iteration; the curve has all its coordinates (`BuildCurveColumns`), the first
  surface of `ObjectContactSurfaceSurface` those of its patches with points. A new active patch of a deformable surface
  gives `UpdateLTGLists`, and the union is built again.
- **The forces**: per point in contact (gap of the data node < 0), the force per length or per area times the weight,
  by the Jacobians of the curve or of the first surface at the point and of the second surface at the closest point
  of the walk, each into the columns of its patch or segment. The search after the step reaches twice the tube radius
  (at least twice the weight of the point) or twice the square root of the area weight.
- **The Jacobian** (`ComputeLocalJacobianODE2`): $\mathbf{K}_x$, $\mathbf{K}_v$, the derivatives of the force of a point by
  its position and velocity, by central differences with the closest point found again (`ContactForceDerivatives`);
  `AddContactPointJacobian` adds $-s_a \mathbf{V}_a^{\mathrm{T}} \sum_b s_b (\mathbf{K}_x \mathbf{P}_b + \mathbf{K}_v
  \mathbf{V}_b)$ over the two sides $a, b$ with the signs $s = \pm 1$, $\mathbf{P}$ the position Jacobian of the point
  of a side and $\mathbf{V}$ that of the velocity of the contact point with the lever of the rotation; without the
  change of the Jacobians and of the closest point with the coordinates. `ObjectContactCurveTriangle` uses it with one
  side.

## 7. The pressure on a surface

`LoadSurfacePressure` puts a pressure on the faces of a surface marker. The parameters, the three modes, the forces
and their Jacobian are on its item page and in the manual section {ref}`sec-theory-solids-pressure`; the faces and
their integration in [solidElements.md](solidElements.md) section 5.

- **The marker computes, the load selects.** `CMarker::GivesSurfacePressure(mode, errorString)` tells whether a marker
  gives the forces of a pressure in a mode, `ComputeSurfacePressure` gives them on the coordinates of
  `GetSurfaceODE2Coordinates(-1)` and, with a triplet vector, their derivatives by these coordinates. The defaults
  refuse, so `LoadSurfacePressure` on `MarkerRigidSurface` or `MarkerShellSurface` is refused at `Assemble`
  (`MainLoadSurfacePressure::CheckPreAssembleConsistency`, with the mode and the reason of the marker), until they
  implement it. The two markers that give it call `Solids::FacePressureForces` per face, so that the shape functions and
  the follower stiffness of a face are in one place.
- **`MarkerSuperElementSurface`** on the mesh nodes of a superelement: the nodal forces of a face act through the
  Jacobians of its mesh nodes, $\mathbf{Q} = \sum_i \mathbf{J}_i^{\mathrm{T}} \mathbf{f}_i$, from
  `GetAccessFunctionSuperElement` per mesh node, as the contacts take them; on `ObjectSolidFEM` and `ObjectGenericODE2`
  (the mesh nodes are nodes) a selection, on `ObjectFFRF` and `ObjectFFRFreducedOrder` the forces and torques on the
  frame and the modal forces.
- **`MarkerNodesSurface`** on point nodes - the nodes of `ObjectSolidTetrahedron` and `ObjectSolidElement`, or any mesh
  of `NodePoint` - has the coordinates of its nodes, 3 per node in the order of `nodeNumbers`, so the Jacobian of a face
  is a selection. Its `faces` index into `nodeNumbers` rather than naming nodes, so that the rows of
  `FEMmodel.GetSolidElementFaceNodes` go in unchanged with `nodeNumbers` the nodes in the order of the mesh nodes, as
  `CreateSolidFEM` returns them. It gives no surface for a contact: `ComputeSurfaceData` and `ClosestSurfacePoint`
  throw.
- **The modes per body.** `Reference` and `Follower` on the bodies without a floating frame (`ObjectSolidFEM`,
  `ObjectGenericODE2`, the nodes of `MarkerNodesSurface`), `BodyFixed` only on `ObjectFFRF` and
  `ObjectFFRFreducedOrder`: they are bodies of small deformation, so the change of the faces by the deformation is of
  the order of the neglected terms, and a pressure that does not turn with the body is not what they are for.
  `BodyFixed` takes the reference faces in the frame, $\mathbf{x}_i = \mathbf{p}_\mathrm{f} +
  \mathbf{A}_\mathrm{f}\,\mathbf{x}_{i,0}$ with the position and rotation of the frame and the reference positions
  $\mathbf{x}_{i,0}$ of the mesh nodes in it. On a body without a floating frame it is refused rather than taken as
  `Reference`, which it would equal there: a silent equality hides a wrong model.
- **The system.** `CSystem::ComputeODE2SingleLoad` has a branch for `LoadType::SurfacePressure`, beside the one of
  `LoadDistributed`: the pressure of the load or its user function, `ComputeSurfacePressure` on all coordinates of the
  marker, times the load factor of the static solver unless a user function gives the pressure. A load is one item of
  the loop of the loads; its faces are not split over tasks. `CSystem::JacobianODE2Loads` skips `Reference` (constant
  forces), appends the follower stiffness of `Follower` as triplets of the marker, $\mathbf{J}_i^{\mathrm{T}}
  \mathbf{K}_{ij} \mathbf{J}_j$, times `factorODE2` and the load factor, instead of differentiating the load by all
  coordinates of its marker, and leaves `BodyFixed` to the numerical derivative of the load, which holds the change of
  the frame and of the $\mathbf{J}_i$ with the coordinates of the body.

| decision | reason |
|---|---|
| a pressure is a load on a surface marker, not a parameter of the solid objects | one load for the meshes, the single elements, the reduced and the floating frame bodies and `ObjectGenericODE2`, with the user function, the load factor and the sensors of the loads |
| one pressure per load; a pressure that differs over the surface is several markers and loads; no parameter `patches` | the simple case stays simple; a pressure as a function of the position (hydrostatic) would be a user function at the points of the face rule, not built |
| one face size per marker: `faces` a rectangular `MatrixI` of 3, 4, 6 or 8 columns; a surface of triangles and quadrilaterals is two markers, each with its load | every user of `faces` (the drawing, the patches of the contacts, the Jacobians) takes the size from the columns; padding with -1 would have needed the size per row, for a rare case |
| quadrilaterals on `MarkerSuperElementSurface` for the pressure only: the contact functions refuse them, `Assemble` refuses them with `patchType = 1` | a quadrilateral patch of the contacts is a separate development; `FEMmodel.GetSurfaceTriangles()` splits the quadrilaterals into triangles for the drawing and the contacts |

Plates and beams carry a surface or line load as follower forces at their integration points
(`LoadForceVector(bodyFixed=True)` on `MarkerBodyRigid`), checked against constant forces in the final directions to
1e-11 for ObjectANCFCable2D, ObjectBeamGeometricallyExact2D and ObjectANCFThinPlate.

## 8. Decisions

| decision | reason |
|---|---|
| the interface (pose and field amplitudes, [interfaceElements.md](interfaceElements.md)) and the surface (geometry for contact) are two markers | they serve different users, ties and contacts; a Gregory patch network has a surface but no interface |
| rectangular patches; a triangle is the collapsed square, a patch type of a marker, not a marker of its own | one closest-point iteration and one evaluation interface for all patches |
| the analytic patches exact (cylinder, sphere, ellipsoid) | a cylinder stays a cylinder: bearings, press fits, balls in bores |
| the deformable patches are the shapes of the elements | compatible with the elements; the smooth patches over mesh nodes are a further type |
| the smooth mesh surface: Gregory triangles with the normals at the mesh nodes weighted by the angles, not Nagata patches, PN triangles or a Loop subdivision surface | G1 also at irregular vertices, which the surface meshes of `FEMmodel` have in many places; Nagata and PN keep a kink at the edges, Loop needs the eigen decomposition at irregular vertices |
| the names: Marker + carrier + what it provides (`MarkerRigidSurface`, `MarkerShellSurface`, `MarkerSuperElementSurface`) | as the curve markers |

## 9. Tests

`surfacesTest.py` (the patches, their derivatives and normals, boxes, the closest point), `contactSphereSurfaceTest.py`
(a ball on a plane, on an incline of three patches, in a bore, on a sphere, hitting a free plate),
`contactSphereDeformableSurfaceTest.py` (a ball on a plate and on a solid block against the same bodies under a point
load, sliding across the elements of a plate and the triangles of a block, hitting a free reduced body; a softer plate
and a heavier ball across a patch switch, #3757), `smoothTriangleMeshTest.py` (the Gregory triangles of a sphere G1 across
all edges, a ball in a bore of triangles against the exact bore and the flat triangles), `smoothMeshSurfaceTest.py`
(`patchType` 1 on a bent block of Tet4: G1 across the edges also deformed, the Jacobians against central differences in
the coordinates, a ball in the bore against the exact bore and the faces), `contactCurveSurfaceTest.py` (a beam on a
plane patch as on the quad of `ObjectContactCurveTriangle`, a rope over a drum on a revolute joint and over the drum as
a smooth triangle mesh), `contactSurfaceSurfaceTest.py` (a cube at rest on a plane, sliding on a plane and on the faces
of a linear solid block, switching their patches and the coordinates), `surfaceNeighboursTest.py` (the neighbours of a
cube of six plane patches, of a `SmoothTriangleMesh`, of the faces of a Tet4 block and of the elements of a plate),
`contactSoftSolidSphereTest.py` (the gap of a point inside a sphere at 90 positions; a steel ball rolling with friction
over a soft mat of Tet10, the contact distributed over the points of the mat against a `SpherePatch`, #3841),
`contactDrawingSettingsTest.py` (the surfaces and their normals drawn by the contact items, the marker drawing its
point only). The examples `contactFlexiblePlate.py` (a ball and a rope on a two-sided plate) and
`contactFlexibleHalfPipe.py` (a ball and a sliding cube on the smooth inner face of a solid half-pipe) run them on
deformable surfaces.

The pressure (section 7): `loadSurfacePressureTest.py` (the two modes on `ObjectSolidFEM`, the Jacobian against the
system, the load factor and the user function, the refusals), `solidPressureTest.py` and `solidFEMPressureTest.py`
(uniaxial stress, a closed surface in equilibrium, a thick-walled cylinder against Lamé), `solidQuadPressureTest.py`
(the quadrilaterals of the hexahedra, wedges and pyramids on both markers, closed surfaces of distorted and curved
elements, the follower stiffness), `loadSurfacePressureFFRFTest.py` (`BodyFixed` on a spinning block of `ObjectFFRF` and
`ObjectFFRFreducedOrder` against `ObjectSolidFEM` with `Follower`), `femSurfaceLoadTest.py` (the consistent nodal loads
of `FEMmodel.GetSurfaceLoadVector` against the load).

## 10. Options, not planned

What the surface markers could carry further; none is a step of the plan, each waits for a model that needs it.

- **A point sliding on a surface**, `ObjectJointSurface`: a position marker on a surface marker,
  $\mathbf{p} - \mathbf{r}(u, v) = \mathbf{0}$ with $(u, v)$ as algebraic coordinates and their tangential balance,
  as `ObjectJointCurve` with $s$ ([curves.md](curves.md) section 5); the patch a state switched after the step. A
  ball joint on a cam, a pin in a slotted surface.
- **Friction and a gap that opens in `ObjectConnectorInterfaceSpringDamper`**: the traction user function covers a
  smooth nonlinear law; a stick-slip law and a gap that opens and closes need a state per integration point - a
  `NodeGenericData` with 3 data coordinates per point (the contact state, the last tangential slip in $u$ and $v$),
  the law of the primitive contacts per point, the switching in `PostNewtonStep` as the surface contacts do
  (`UpdateContactPointState`). The interface then is a bolted joint or a press fit whose contact can slip and open;
  the regularized friction of the user function covers the first uses.
- **`MarkerSuperElementInterface` on `ObjectFFRF`**, refused at Assemble: its mesh nodes are local coordinates in the
  frame, so the Jacobian needs $w_i \boldsymbol{\Phi}^{(i)\mathrm{T}} \mathbf{R}^{\mathrm{T}} \mathbf{A}$ in the
  columns of the local node coordinates, with the frame rotation $\mathbf{A}$, and nothing in those of the frame;
  this case in `ComputeMarkerData` and a test as for `ObjectGenericODE2`. `ObjectFFRF` is the full, slow formulation
  of which `ObjectFFRFreducedOrder` is the reduced one, and its users take the reduced body.
- **Many pairs**: the surface contacts are single items that follow their closest points locally. Many patches
  against many bodies - the broad phase over the boxes of the patches, the parallel loop over the pairs, the mortar
  contact of two surfaces - belong to the contact module (`docs/dev/design/futureContactModule.md`); the markers give
  it the boxes of the patches and the coordinates of each patch without a second representation.
