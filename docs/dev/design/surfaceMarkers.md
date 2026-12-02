# Markers for 3D surfaces: the evaluation and how the open steps are done

A design note for the open steps of revision1.15 group RG17 (RG17.7 smooth surfaces over a mesh, RG17.8 the contacts
of curves and surfaces with surfaces, RG17.9 the general shape markers, RG17.11 the patch of a contact point during the
Newton iteration), evaluated 2026-12-01. What is built and how it
works is in [docs/dev/internals/surfaces.md](../internals/surfaces.md) (the surface, the three surface markers,
`ObjectContactSphereSurface`) and [docs/dev/internals/interfaceElements.md](../internals/interfaceElements.md)
(`MarkerSuperElementInterface`, `ObjectJointInterface`, `ObjectConnectorInterfaceSpringDamper`); this note says for
each open piece which interfaces it plugs into, the options, and a recommendation. Section 7 is the proposed order.

## 1. The evaluation

| piece | state | what is missing |
|---|---|---|
| the surface `EGeometry::Surface`: plane, cylinder, ellipsoid, Bezier patches | built, exact analytic patches | a smooth triangle patch for meshes (section 3) |
| `MarkerRigidSurface` (patches on any rigid marker) | built | - |
| `MarkerPlateSurface` (`ObjectANCFThinPlate`, C1 across the elements) | built | - |
| the Gregory triangle (patch type 5, `surfaces.SmoothTriangleMesh`) on `MarkerRigidSurface` | built (RG17.7.1), G1 across the edges | - |
| `MarkerSuperElementSurface` (flat or curved triangles of mesh nodes) | built, C0 across the triangles; `patchType` 1 the Gregory triangles over the corners, G1 (RG17.7.2) | - |
| `ObjectContactSphereSurface` | built, numerical Jacobian | an analytic Jacobian (section 5.3) |
| a curve against a curve: `ObjectContactCurveCurve` (two tubes) | built (revision2026c group RG23), point and line contact blended by the crossing angle, friction, numerical Jacobian | an analytic Jacobian (curveMarkers.md, section 6) |
| a curve or a surface against a surface: `ObjectContactCurveSurface`, `ObjectContactSurfaceSurface` | built (RG17.8), Gauss points against the surface, each with its active patch; the closest point continues across the edges (RG17.11, section 4.5) | - |
| a point sliding on a surface (a joint) | not built, no step | option in section 4.3 |
| `MarkerSuperElementInterface` | on `ObjectFFRFreducedOrder`, `ObjectSolidFEM` and, since #3827, `ObjectGenericODE2` | `ObjectFFRF` (section 5.2) |
| `ObjectConnectorInterfaceSpringDamper` | built, smooth traction laws | a state per point for friction and opening (section 5.1) |
| volume markers (RG17.9, #2980) | not needed: a point inside a mesh is `MarkerSuperElementPosition` with the weights of `FEMinterface.GetEmbeddedPoint` | - |

The surfaces are complete for rigid bodies, plates and the faces of meshes, and the single sphere contact proves the
pattern (stateless marker, the patch a state of the user, switched after a converged step). The gaps are the smoothness
of mesh surfaces, which a sliding contact on a curved mesh feels as the jump of the normal at the edges, and the
contacts other than the sphere.

## 2. The interfaces a new piece plugs into

Every open piece uses the same four layers; a new patch type or contact touches only some of them.

**(a) The geometry**, `src/Linalg/GeometrySurface.h`:

- `SurfacePatch` (type and data of one row of the patch matrix) and `Surface::EvaluatePatch(patch, u, v, SurfacePoint&)`,
  which fills the position, the first and second derivatives by $(u, v)$, the unit normal and its derivatives;
- `Surface::BoundingBox(patch)` for the search over the patches;
- `ClosestPointOnPatch(Evaluate, x, u, v)`, a template on any evaluation function, shared by the rigid and the deformable
  patches: a new patch type gets its closest point by giving `Evaluate`;
- on the Python side the patch matrix (`python/exudyn/surfaces.py`: `PlanePatch`, ..., `SurfaceMatrix`) and the
  binding `exudyn.cUtilities.Surface` for tests.

**(b) The marker** (`CMarker`, type `Marker::Surface`), five functions:

| function | what a new marker or patch type provides |
|---|---|
| `ComputeSurfaceData(patch, u, v, computeJacobian, SurfaceMarkerData&, configuration)` | position, $\mathbf{r}_{,u}$, $\mathbf{r}_{,v}$, the second derivatives, the normal and its derivatives, the velocity and angular velocity at fixed $(u, v)$; with `computeJacobian` `positionJacobian` and `rotationJacobian` in the columns of `GetSurfaceODE2Coordinates(patch)` |
| `ClosestSurfacePoint(x, patch, u, v, allPatches, searchDistance, configuration)` | the closest point on `patch` from $(u, v)$, or over the patches whose boxes are within `searchDistance` |
| `NumberOfSurfacePatches()` | the number of patches |
| `GetSurfaceODE2Coordinates(patch, ltg)` | the coordinates of a patch (-1: of all patches), in the order of the Jacobian columns |
| `SurfaceCoordinatesDependOnPatch()` | true if the coordinates change with the patch (deformable surfaces) |

A deformable patch fills a `DeformableSurface::NaturalPoint` (position, first and second derivatives by the natural
coordinates, velocity and its first derivatives) plus the Jacobians $\mathbf{J}$, $\mathbf{J}_{,\xi}$, $\mathbf{J}_{,\eta}$, and a
`PatchMap` from $(u, v)$; `DeformableSurface::SurfaceData` and `SurfaceJacobians` make the `SurfaceMarkerData` from them,
with the offset along the normal and the rotation Jacobian $\tilde{\mathbf{n}}\mathbf{J}_n$. So a new deformable patch type
only computes the natural point and its Jacobians.

**(c) The user** (a connector or contact, as `CObjectContactSphereSurface`):

- a data node with the patch and $(u, v)$ of each contact point, plus the contact state (gap, tangential velocity,
  impact velocity); a member `activePatch` for the current configuration, -1 at the start (`PatchOfCoordinates`: the
  closest patch at the reference configuration);
- `CObjectConnector::GetSurfacePatch(localMarker)` returns the active patch, so that the LTG lists of the item are the
  coordinates of that patch where `SurfaceCoordinatesDependOnPatch()`;
- in `ComputeODE2LHS` the closest point on the active patch from the $(u, v)$ of the data node, the force through
  `positionJacobian` and `rotationJacobian`;
- in `PostNewtonStep` the closest point over the patches near it, a switch of the patch with `UpdateLTGLists` and
  the error of the switch, then the contact state as the primitive contacts (`ContactPrimitiveForce`,
  [contactPrimitives.md](../internals/contactPrimitives.md));
- a failure of the closest point recorded in `exudyn.diagnostics.localIterations` (`closestPoint`).

**(d) Python and the documentation**: the item definition in `definitions/itemDefsObjects.py` or `itemDefsMarkers.py`
(parameters, outputs, description, mini example), a `mbs.Create...` function where a model needs several items, the
helpers of `FEMinterface` that give the faces or the interface of a mesh, the manual page
[theorySurfaces.md](../../manual/theorySurfaces.md), the internals page, a test model per item.

## 3. Smooth surfaces over the nodes of a mesh (RG17.7)

The faces of `MarkerSuperElementSurface` are the shapes of the elements: C0 across their edges, the normal jumps
there. A ball sliding over a curved mesh feels the jumps as force peaks and a rough motion; gears, cams and joints on
meshed bodies need a smooth surface.

### 3.1 The options

| option | patch | continuity | data per triangle | effort |
|---|---|---|---|---|
| A Nagata patches (Nagata 2005; used for FE contact smoothing, Neto, Oliveira, Menezes 2014) | quadratic triangle from the 3 vertex positions and normals | G0 across the edges, the normals close to continuous | 6 points | small |
| B PN triangles (Vlachos et al. 2001) | cubic Bezier triangle from the vertex positions and normals, the normal a separate quadratic field | G0, the normal field continuous but not that of the geometry | 10 points | small |
| C Gregory triangles (Walton, Meek 1996; Loop et al. 2009) | quartic triangle whose interior points are blended rationally, the edge curves and the cross-boundary tangents built from the vertex data of both faces at an edge | G1 everywhere, also at irregular vertices | 15 points, 3 of them pairs | medium |
| D Loop subdivision surface (Stam 1998 for the evaluation) | the limit surface of the control mesh | C2, C1 at irregular vertices | the 1-ring of the triangle (12 nodes regular) | large, the irregular vertices need the eigen decomposition |

The vertex normals are the second choice; they make the patch depend on the neighbours of its nodes:

| normals | what | patch coordinates |
|---|---|---|
| N1 the mean of the current face normals at a vertex, weighted by the angles (area weights tilt the normal where the triangles of a grid are split unevenly) | follows the deformation; nonlinear in the node positions | the nodes of the 1-ring of each vertex of the face |
| N2 reference normals turned by the rotation of the 1-ring (polar decomposition) | follows large rotations, not the bending of the 1-ring | the same, more work |
| N3 reference normals turned by the rotation of the body frame | exact for `ObjectFFRFreducedOrder` with small deformations; the rigid case | the frame only |

### 3.2 How it is done

1. **The patch** in `GeometrySurface.h`: a function `GregoryTriangle(controlPoints, u, v, SurfacePoint&, weights)` that
   evaluates the patch on the collapsed square of `TriangleMap` and also returns the weights of the control points in
   the position and its derivatives - the patch is linear in its control points, so the Jacobian is
   $\mathbf{J} = \sum_k B_k(u, v)\,\partial\mathbf{P}_k/\partial\mathbf{q}$. A function
   `GregoryControlPoints(p[3], n[3], edgeData)` builds the control points from the vertex positions and normals and the
   edge tangents of the neighbours (the same for both faces at an edge, which makes it G1).
2. **On rigid bodies** (the cheap test of the patch): a patch type 5 of `EGeometry::Surface` with the control points as
   its data, and `surfaces.SmoothTriangleMesh(points, triangles, normals=None)` in Python, which computes the control
   points (normals N3 of the mesh) and returns the rows of the patch matrix for `MarkerRigidSurface`. A meshed rigid
   gear or cam gets a smooth surface without any marker change.
3. **On meshes**: a parameter `patchType` of `MarkerSuperElementSurface` (0: the faces, as now; 1: smooth), and at
   `PostAssemble` the topology of `faces`: per vertex its 1-ring, per edge the two faces. Per evaluation the vertex
   normals N1 from the current mesh node positions, the control points, the natural point and the Jacobians in the
   columns of the 1-ring nodes; `GetSurfaceODE2Coordinates(patch)` gives these columns (one
   `SuperElementMarkerInterface` per mesh node exists already). The derivatives of the normals by the node positions:
   first numerically per patch (some 10 to 20 nodes), analytic later - a face normal is $(\mathbf{b} - \mathbf{a}) \times
   (\mathbf{c} - \mathbf{a})$ normalized.
4. **Boxes**: the convex hull of the control points, as for the Bezier patches.
5. **The test**: a ball sliding over a curved mesh (a cylinder of triangles) on the faces and on the smooth patches,
   against the same ball on the analytic cylinder patch: the force on the smooth patches without the peaks at the edges.

The construction in step 1 needs no edge data of the neighbours: the cubic edge and the vector $\mathbf{b}(t)$ of the
cross-boundary derivative depend only on the two corners and normals of the edge, so a triangle is built from its
own three corners and normals, and the neighbours enter only through the vertex normals
(docs/dev/internals/surfaces.md, section 2). For the meshes (step 3) the Jacobian of a patch is
$\sum_k W_k\,\partial\mathbf{C}_k/\partial\mathbf{q}$, with $\mathbf{C}_k$ functions of the 3 corners and the 3 normals, the
normals N1 of the 1-ring nodes.

### 3.3 Recommendation

C with N1, built in the order rigid (step 2), then meshes (step 3). The G1 continuity is what a sliding contact needs;
A and B keep a kink at the edges, smaller than that of the faces, and D needs the special treatment of irregular
vertices, which the surface meshes of `FEMinterface` have in many places. A is a fallback if C proves too slow: its evaluation is a
fraction of C, the interfaces the same.

## 4. Contacts of curves and surfaces with surfaces (RG17.8)

Single items with the law of the primitive contacts, as `ObjectContactSphereSurface`; many patches and many pairs - the
broad phase, the parallel loop - belong to the contact module (RG18, [futureContactModule.md](futureContactModule.md)).

### 4.1 ObjectContactCurveSurface: a tube against a surface

Markers `[curve marker, surface marker]`, a tube radius, the parameters of the primitive contact law, as
`ObjectContactSphereSurface`. A cable on a drum, a rope over a sheave, a shaft in a bore are line contacts; a point
contact is the exception.

| option | geometry | data | remark |
|---|---|---|---|
| A one closest pair | Newton in $(s, u, v)$ on the gradient of $\frac{1}{2}|\mathbf{c}(s) - \mathbf{r}(u, v)|^2$ | segment, $s$, patch, $u$, $v$, gap, $v_t$, $v_{imp}$ | singular where the tube lies on the surface (any $s$ fits) |
| B points along the curve | `numberOfIntegrationPoints` Gauss points per curve segment at fixed $s$, each a sphere of the tube radius against the surface: the closest point as in `ObjectContactSphereSurface` | per point: patch, $u$, $v$, gap, $v_t$, $v_{imp}$ | the line load of `ObjectContactCurveTriangle` (#3699) on a surface marker; regular for line and point contacts alike |
| C A and B blended by the angle | as the built `ObjectContactCurveCurve` does for two tubes | both | two code paths |

The curve-curve contact is the model for all three: `ObjectContactCurveCurve` (internals/curves.md, section 7) has
the point contact at the closest points of the two curves (A, a local Newton iteration in $(s_0, s_1)$), the line
contact by `numberOfIntegrationPoints` points of a window on curve 0, each projected on curve 1 (B), and blends them
linearly between `lineContactAngle` and `pointContactAngle` of the crossing angle (C; Meier, Wall, Popp, CMAME 315,
2017), because A is singular for parallel tubes and B misses a crossing. Against a surface the line contact is the
regular case and a crossing is a point of B, so B alone suffices; the points cover the whole curve instead of a
window, as a curve on a surface touches along its length, not in one zone.

How (B): the points of all segments of the curve (as `ObjectContactCurveTriangle`, which maps the columns of each
segment into all coordinates of the curve, `CurveColumns`), each with its active patch in the data node; the LTG lists
are all coordinates of the curve plus those of the patches of the points - on a deformable surface the union of the
active patches, rebuilt in `PostNewtonStep` when a point changes its patch. The force of a point acts on the curve by
`ComputeCurveData` at its $s$ and on the surface by `ComputeSurfaceData` at its $(u, v)$; the Jacobian numerical first.
The closest-point code of `ObjectContactSphereSurface` is moved into a function shared by both items.

Done (RG17.8.1, #3833): B as described. 4 Gauss points per segment, 6 data values per point as the sphere; the
coordinates of the surface given by the connector itself through `CObjectConnector::GetMarkerODE2Coordinates`, the
union of the active patches; the shared code in `src/ImplObjects/SurfaceContact.h` (closest point, gap, switch, state
after a step), which `ObjectContactSphereSurface` and `ObjectContactCurveTriangle` use too. The Jacobian not numerical:
the derivatives of the force of each point by its position and velocity, through the Jacobians of both markers
(internals/surfaces.md, section 6), as fast as the numerical one of the few coordinates of a rigid drum and without
its cost on a beam of many. contactCurveSurfaceTest: a beam on a plane patch rests at the same heights as on the quad
of `ObjectContactCurveTriangle` (to round-off), a rope over a drum on a revolute joint carries its weight, and over the
drum as a smooth triangle mesh (24 x 2 quads) it lies as over the exact one to $10^{-5}$ m.

### 4.2 ObjectContactSurfaceSurface: a surface against a surface

| option | what | remark |
|---|---|---|
| A node-to-surface (one pass) | the points of a grid on the patches of surface 0 (Gauss points, `pointsPerPatch` squared) against surface 1, a penalty per point | simple, the same per-point code as 4.1; locks or penetrates when the grids do not fit |
| B two passes | A in both directions, half the stiffness each | symmetric, twice the points |
| C mortar | the gap integrated over the overlap in a weak sense | exact pressures, much work; for the contact module |

How (A): the same per-point code as 4.1 with the points on surface 0 from `ComputeSurfaceData` at fixed $(u, v)$; the
LTG lists all coordinates of surface 0 plus the active patches of surface 1; the data node per point as in 4.1. A
parameter `patches0` limits the patches of surface 0 that carry points (the contact zone).

Done (RG17.8.2, #3834): A, with `pointsPerPatch` (1 to 5, default 3) Gauss points along u and v, the force per area
by $w_a w_b |\mathbf{r}_{0,u} \times \mathbf{r}_{0,v}|$, and a point only where it faces surface 1 ($\mathbf{n}_0 \cdot
\mathbf{n}_1 < 0$), so that a closed body can give all its faces. B is a second item with the markers swapped, so no
flag. contactSurfaceSurfaceTest: a cube of six plane patches at rest on a plane at the penetration $mg/(k a^2)$ to
$10^{-9}$ with only the 9 points of its bottom in contact, sliding with friction $v_0^2/(2\mu g)$, and over the faces of
a linear solid block (the points switch 12 patches, the coordinates with them) 1.6 percent farther, by the compliance
and the vibration of the block.

### 4.3 A point sliding on a surface (option, no step)

`ObjectJointSurface`: a position marker on a surface marker, $\mathbf{p} - \mathbf{r}(u, v) = \mathbf{0}$ with $(u, v)$ as algebraic
coordinates and their tangential balance, as `ObjectJointCurve` with $s$ (internals/curves.md, section 5); the patch a
state switched after the step. A ball joint on a cam, a pin in a slotted surface. Only if a model asks for it.

### 4.4 Recommendation

4.1 B first: it is the per-point contact of the sphere item repeated along a curve, it covers the line contacts, and
4.2 A is the same code with the points on a surface. Then 4.2 A, with B as a flag. The point-on-surface joint and the
mortar contact are left to a model or to the contact module.

### 4.5 The patch of a contact point during the Newton iteration (RG17.11, #3835)

The surface contacts keep the patch of each point fixed during the Newton iteration of a step and switch it after the
step; the discontinuous iteration repeats the step only if the error of the switch, the contact stiffness times the
decrease of the distance, exceeds its tolerance. On a G1 surface the distance to the edge of the old patch exceeds the
distance to the neighbouring patch only quadratically in the overshoot beyond the edge, so the error stays small and
the step is accepted with the force of the rounded edge: smoothMeshSurfaceTest with 500 steps has force peaks of up to
0.8 N at the edges (m g = 9.81 N). A second cost of the same design: the search over all patches in reach after every
step, for every point - in contactCurveSurfaceTest the rope over the drum of 96 Gregory triangles spends 90 percent
of its time there.

| option | what | remark |
|---|---|---|
| A continue across the edge | the neighbour across each edge of a patch, built once per surface marker; when the closest point stops at an edge with the gradient pointing outward, the iteration continues on the neighbour, from its point closest to the edge point | the force during the iteration is that of the true closest point, C1 on a G1 surface, so Newton converges and the peaks vanish; a deformable surface gives a point the coordinates of its patch and of the edge neighbours, so that the lists stay fixed during the iteration |
| B a smaller step at a switch | `recommendedStepSize` to the time the point reaches the edge, as for a gap | costs steps at every edge, many for a line or an area contact |
| C a tighter error | the change of the force instead of the stiffness times the distance | repeats steps, does not remove the cause |

How (A):

- the neighbours: a marker function `SurfacePatchNeighbours(patch, neighbours[4])` for the four edges $u = 0, 1$,
  $v = 0, 1$ (-1: none, and none for the collapsed edge $v = 1$ of a triangle). For `MarkerRigidSurface` from the patch
  matrix by comparing the edge curves at three points (one pass at Initialize; a SmoothTriangleMesh knows them from
  its triangles); for `MarkerSuperElementSurface` from the shared mesh nodes of the faces; for `MarkerPlateSurface`
  from the elements;
- `SurfaceClosestPoint` (SurfaceContact.h) walks: at most two steps onto a neighbour per evaluation, each from the
  closest point of the neighbour to the edge point; the patch of the point is then a local of the evaluation, and the
  active patch of the item follows it in `PostNewtonStep` as today;
- on a deformable surface `BuildSurfaceColumns` adds the coordinates of the edge neighbours of each active patch, so a
  walk inside the 1-ring of patches needs no new lists; a walk beyond it is caught after the step as today;
- the search after the step over all patches is then needed only where a point is not in contact and may approach
  another part of the surface: a point in contact, or one whose closest point is inside its patch and nearer than the
  focal distance of the surface, keeps its patch by the walk. Measured on the rope over the meshed drum.

Recommendation: A. Tests: smoothMeshSurfaceTest's ball with 500 steps without the peaks (below the 0.06 m g of the
fine steps), contactCurveSurfaceTest's rope over the meshed drum at the time of the exact drum.

Done (RG17.11): A, with two changes found on the way. The search after the step stays for all points, as a point in
contact on a plane next to a wall (a ball in the corner of a box of plane patches) would otherwise never see the wall:
it reaches only twice the contact radius - a part farther away does not touch within a step - and the closest point of
a far point takes the Gauss-Newton matrix where the Hessian is not positive, whose failure from the middle of a Gregory
triangle restarted on 81 samples and cost most of the search. A walk takes at most three steps per evaluation (a vertex
of six triangles), and a point exactly over an edge (tangential distance below $10^{-10}$ of the distance) stays on its
patch. The ball of smoothMeshSurfaceTest with 500 steps: $2.5 \cdot 10^{-3}\,m g$ from the exact bore (before $0.083\,m
g$); the rope over the meshed drum 0.65 s against 0.19 s of the exact drum (before 2.05 s): the remaining factor is the
evaluation of the Gregory triangles against the analytic cylinder, not the search.

## 5. Open points of the built items

### 5.1 ObjectConnectorInterfaceSpringDamper: friction and a gap that opens

The traction user function covers a smooth nonlinear law; a stick-slip law and a gap that opens and closes need a
state per integration point. How: a `NodeGenericData` with 3 data coordinates per point (contact state, the last
tangential slip in $u$ and $v$), the law of the primitive contacts per point with its friction regimes, the switching
in `PostNewtonStep` as `ObjectContactSphereSurface` does. The interface then is a bolted joint or a press fit whose
contact can slip and open. Recommendation: only with a model that needs it (a bolted flange); the regularized friction
of the user function covers the first uses.

### 5.2 MarkerSuperElementInterface on ObjectGenericODE2 and ObjectFFRF

Done for `ObjectGenericODE2` (#3827): its mesh nodes are its nodes, so the amplitudes and their Jacobian are those of
`ObjectSolidFEM` with `rotationMode` BestFit; interfaceGenericODE2Test joins two linear blocks of
`FEMinterface.CreateLinearFEMObjectGenericODE2` by the joint and by the layer, which bend and stretch as one block to
0.4 percent, and checks the amplitudes against the projection of the nodal displacements relative to the best-fit
motion to $10^{-18}$.

`ObjectFFRF` is refused at Assemble. Its mesh nodes are local coordinates in the frame: the amplitudes could be computed
as for the bodies without a frame (the global mesh node positions are available), but the Jacobian needs
$w_i\boldsymbol{\Phi}^{(i)\mathrm{T}}\mathbf{R}^{\mathrm{T}}\mathbf{A}$ in the columns of the local node coordinates, with the frame rotation
$\mathbf{A}$, and nothing in those of the frame. Option: this case in `ComputeMarkerData` and a test as for
`ObjectGenericODE2`. Recommendation: not now, as `ObjectFFRF` is the full, slow formulation of which
`ObjectFFRFreducedOrder` is the reduced one, and its users take the reduced body.

### 5.3 ObjectContactSphereSurface: an analytic Jacobian

Numerical today, as most curve contacts. How: as `ObjectContactCircleCurve` on `MarkerBeamCurve` (#3698): the closest
point once, the change of $(u, v)$ from the closest-point condition, the law by central differences in its inputs, and
a marker function `ComputeSurfaceJacobianDerivative(patch, u, v, force)` with $\partial(\mathbf{J}_{pos}^{\mathrm{T}}\mathbf{f})/\partial\mathbf{q}$
for the deformable markers. Recommendation: after 4.1, measured on a ball on a plate with many elements, where the
numerical Jacobian over the coordinates of a patch costs most.

## 6. The general shape markers (RG17.9, #2980)

#2980 asked for a marker that gives the shape of a body, positions at varying local coordinates and their Jacobians,
for contact and sliding on beams, plates, shells and flexible surfaces. The curves (rigid, beams, superelements) and the
surfaces (rigid, plates, mesh faces) give exactly that. What remains is a point **inside** a volume:

| option | what |
|---|---|
| A nothing new | a point at fixed local coordinates inside a mesh is `MarkerSuperElementPosition` with the nodes of its element and the shape function values as weights; a helper `FEMinterface.GetEmbeddedPoint(point)` that returns them (the element containing the point, its natural coordinates by Newton, the shape functions) |
| B a volume marker | a point at varying natural coordinates of a volume element with its Jacobians, as the surface markers - no model asks for a point moving through a volume |

Done (RG17.9): A. `FEMinterface.GetEmbeddedPoint(point, elementSet=None)` searches the tetrahedra (Tet4, Tet10) whose
boxes contain the point, solves for the natural coordinates (linear, then Newton for Tet10), takes the element the
point is deepest in and returns its nodes and the shape functions there; femEmbeddedPointTest checks the geometry to
$10^{-12}$ and the bending line of a block at points between the nodes to 1.5 percent. #2980 closed with it.

## 7. Proposed order

1. RG17.9: `FEMinterface.GetEmbeddedPoint` and #2980 closed (done).
2. RG17.7 in two parts: the Gregory triangle on rigid surfaces (`SmoothTriangleMesh`, patch type 5; done, RG17.7.1),
   then `patchType` of `MarkerSuperElementSurface` with the normals N1; the ball on a meshed cylinder (done, RG17.7.2).
3. RG17.8: `ObjectContactCurveSurface` with points along the curve (4.1 B), then `ObjectContactSurfaceSurface` node to
   surface (4.2 A) (done).
4. RG17.11: the closest point continues across the edges during the Newton iteration (4.5; done).
5. On request of a model: friction and opening of the interface layer (5.1), the analytic Jacobian of the sphere
   contact (5.3), `ObjectFFRF` interfaces (5.2), the point-on-surface joint (4.3).
