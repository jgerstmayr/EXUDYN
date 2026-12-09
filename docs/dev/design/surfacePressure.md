# Surface pressure as a load: LoadSurfacePressure on surface markers

The design note of plan step RG15.10: a pressure on the faces of a body is a load of its own, applied through a surface
marker; it replaced the parameters `pressureFaces`, `pressures` and `followerPressure` of `ObjectSolidTetrahedron` and
`ObjectSolidFEM`. Written 2026-12-08 (1.14.193.dev1) from the code of the pressure faces; RG15.10.2 and RG15.10.4 are
built (2026-12-09, #3976, #3977), RG15.10.3 (#3986) and RG15.10.5 (#3985); section 1 describes the code before them;
the open sub-steps are in the plan.

| part | state | plan |
|---|---|---|
| section 2, the load | built (#3976) | RG15.10.2 |
| section 3, the three modes | built (#3976, #3986) | RG15.10.2, RG15.10.3 |
| section 4, `MarkerNodesSurface` | built (#3977) | RG15.10.4 |
| section 5, the Jacobians | built; `BodyFixed` by numerical differentiation of the load | RG15.10.2 to RG15.10.4 |
| section 6, quad faces | built for the pressure (#3985) | RG15.10.5 |

## 1. What was there (before RG15.10.2)

- **The pressure faces of the objects.** `ObjectSolidTetrahedron` has `pressureFaces` (local faces 0..3), `pressures`
  (one per face, or one for all) and `followerPressure`; `ObjectSolidFEM` has `pressureFaces` as rows
  `[element, local face]`, `pressures` and `followerPressure`. Both call `SolidTetrahedron::AddFacePressure` of
  `src/Solids/SolidFaces.h`: the nodal forces $\fv_i = -p \int N_i\, (\xv_{,\xi} \times \xv_{,\eta})\, d\xi\, d\eta$ of
  a face of 3 or 6 nodes, with the follower stiffness for the current faces, analytic or by central differences
  (`numericalJacobian`). `ObjectSolidFEM` adds them inside the element forces (`AddElementPressures`), so in the
  parallel tasks of the elements; the pressure is scaled by the load factor of the static solver.
- **The surface markers.** `MarkerSuperElementSurface` gives patches of 3 or 6 mesh nodes, outward, on
  `ObjectSolidFEM`, `ObjectFFRF`, `ObjectFFRFreducedOrder` and `ObjectGenericODE2`; the mesh node positions come from
  `GetMeshNodePosition` in any configuration, the Jacobian of a mesh node from `GetAccessFunctionSuperElement`
  (`MeshNodeJacobian`). Today its only users are the contacts (marker type `Surface`).
- **The load types.** `LoadType::SurfacePressure` (= `Marker::BodySurfaceNormal`) exists in `OutputVariable.h` and
  is unused. `LoadDistributed` is the pattern for a load that a body or a marker integrates itself: `CSystem.cpp`
  computes it in its own branch (`body.ComputeDistributedLoad`), `CSystemJacobians.cpp` takes its analytic Jacobian
  in its own branch (`body.ComputeDistributedLoadJacobian`) instead of differentiating the load numerically.
- **The users.** The tests `solidPressureTest.py`, `solidFEMPressureTest.py`, `solidFEMLinearStiffnessTest.py`; the
  surface sets of `FEMmodel` (`AddSurfaceSet`, rows `[element, face]`) and `GetSolidElementFaces`, which give
  `pressureFaces`. No example and no mini example uses the pressure faces.

## 2. The load `LoadSurfacePressure`

| parameter | type | meaning |
|---|---|---|
| `markerNumber` | MarkerIndex | a surface marker: `MarkerSuperElementSurface` or `MarkerNodesSurface` |
| `pressure` | Real | the pressure, positive pushing into the body against the outward normal; times the load factor in the static solver |
| `pressureMode` | `exu.PressureMode` | `Reference`, `BodyFixed` or `Follower`, section 3 |
| `loadUserFunction` | | `UF(mbs, t, load, pressure)` returns the pressure, as the scalar loads (no load factor) |
| `visualization` | | `show`; an arrow at the center of each loaded face, of `loads.defaultSize`, against the normal |

- A pressure that varies over the surface is several markers, one per loaded region, and several loads; a
  pressure as a function of the position (hydrostatic) is a later `pressureUserFunction(mbs, t, load, position,
  normal)` evaluated at the points of the face rule, not part of RG15.10.
- One value per load, not one per face: different pressures are different loads (two tests use `pressures` per
  face; they become one load per value).
- `GetLoadValues` and `SensorLoad` give the pressure (times the load factor), as for `LoadCoordinate`.
- The load type is the existing `LoadType::SurfacePressure`; Assemble refuses a marker that is not of type `Surface`
  or does not give the pressure forces (section 5), and a mode its object does not allow (section 3).

## 3. The three modes

| mode | faces | force | stiffness |
|---|---|---|---|
| `Reference` | the reference positions of the mesh nodes, in the global frame | constant | none |
| `BodyFixed` | the reference positions turned and moved with the floating frame | turns with the frame | the frame part, by central differences first |
| `Follower` | the current positions of the mesh nodes | follows the deformed faces | follower stiffness, unsymmetric |

- `Reference` and `Follower` are `followerPressure=False` and `True` of today.
- Each object allows only the modes intended for it; Assemble refuses the others with the object and the mode named:

  | object | modes |
  |---|---|
  | `ObjectSolidFEM`, `ObjectGenericODE2`, the single elements (`MarkerNodesSurface`) | `Reference`, `Follower` |
  | `ObjectFFRF`, `ObjectFFRFreducedOrder` | `BodyFixed` |

- `BodyFixed` is for the bodies with a floating frame, `ObjectFFRF` and `ObjectFFRFreducedOrder`: the pressure of a
  fluid on a rotating part with small deformation, the faces taken as undeformed in the frame, so that the force is
  linear in the pressure and turns with the body. The marker gives the faces by
  $\LU{0}{\xv}_i = \LU{0}{\pv}_\mathrm{ref} + \LU{0b}{\Am}\, \LU{b}{\xv}_{i,0}$ of the frame node. On a body without a
  floating frame (`ObjectSolidFEM`, `ObjectGenericODE2`, single elements) it is refused: there it would mean
  the same as `Reference`, and a silent equality hides a wrong model.
- The floating frame bodies take `BodyFixed` only: they are bodies of small deformation, so the follower part of the
  deformed faces is of the order of the neglected terms, and a pressure that does not turn with the body
  (`Reference`) is not what they are for.
- The generalized forces are the nodal forces of `FacePressureForces` projected by the Jacobians of the mesh nodes,
  $\fv_q = \sum_i \Jm_i^\mathrm{T} \fv_i$: for `ObjectSolidFEM` and `ObjectGenericODE2` (mesh nodes are nodes) the
  forces go to the node coordinates directly; for the floating frame bodies through `GetAccessFunctionSuperElement`,
  as the contacts do with the same marker, which gives the frame forces and torques and the modal forces.

## 4. `MarkerNodesSurface` for the single elements

The single elements (`ObjectSolidTetrahedron`, `ObjectSolidElement`) are one element each; a surface across many of
them is a surface on their nodes, not on a body.

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | the nodes of the surface (`NodePoint`, 3 position coordinates) |
| `faces` | MatrixI | rows of 3 or 6 indices into `nodeNumbers` (later 4 or 8, section 6), outward, as `MarkerSuperElementSurface.faces` |

- Indices into `nodeNumbers` rather than node numbers: the same rows as `FEMmodel.GetSurfaceTriangles()` with
  `nodeNumbers` the list of nodes returned by `CreateSolidTetrahedraFromFEM` (and by its successor for the other
  element types, RG15.8.8), so that the user passes the two lists of the FEM model unchanged.
- The marker type is `Surface`; its coordinates are those of its nodes (3 per node), so the Jacobian of a face is a
  selection, no access function. It gives the pressure forces and their Jacobian (section 5). The contact interface
  (`ComputeSurfaceData`, `ClosestSurfacePoint`, the patch neighbours) is the same code as the flat triangles of
  `MarkerSuperElementSurface` and follows later, as its own issue - it would let the contacts act on the single
  elements, which they cannot today.
- It is not tied to the solid elements: any `NodePoint` mesh (mass points with springs, a cloth of `ObjectANCFCable`
  nodes would need their position coordinates) can carry a pressure.
- `BodyFixed` is refused (no frame).

## 5. The force and the Jacobian

- **The marker computes, the load selects.** A new virtual of `CMarker`,
  `ComputeSurfacePressure(cSystemData, pressure, mode, generalizedLoad, jacobian)`, the forces on the
  coordinates of `GetSurfaceODE2Coordinates(-1)` (all coordinates of the surface) and, with a jacobian, their
  derivatives by these coordinates. The default throws; Assemble checks with `Marker::Surface` and a
  `GivesSurfacePressure()` flag, so that `MarkerRigidSurface` and `MarkerShellSurface` are refused with the item
  named, until they implement it.
- The face integration stays in `src/Solids/SolidFaces.h` (`FacePressureForces`, `AddFacePressure`), shared by the
  objects (until their parameters go, RG15.10.4) and the markers: one place for the shape functions and the follower
  stiffness of a face.
- **`CSystem.cpp`**: a branch `loadType == LoadType::SurfacePressure` beside the `Distributed` branch, the pressure
  times the load factor (or the user function), `marker->ComputeSurfacePressure` into `temp.generalizedLoad`, and
  the ltg of the marker's coordinates.
- **`CSystemJacobians.cpp`**: a branch beside the `Distributed` one; `Reference` has no Jacobian (skipped, as a
  constant load), `Follower` and `BodyFixed` add the marker's Jacobian as triplets, times `factorODE2 * loadFactor`
  with the sign of the numerical path. For the floating frame bodies the Jacobian of `BodyFixed` and `Follower` holds
  the derivative of the projection $\Jm_i$ as well; the first version takes it by central differences over the
  coordinates of the body in the marker (the numerical path of the loads does that anyway), the analytic one later
  if measured slow.
- **Performance.** `ObjectSolidFEM` adds its pressures today in the parallel element tasks; a load is one task of
  the load loop. A load on 10^4 faces of 6 nodes costs about as much as the elements of one face layer; split the
  patches of one load over the tasks only when a measurement shows the load loop on top.
- **Results.** The forces are the same sums in another order: the tests reach their results to round-off, not to the
  bit (the plan says so for RG15.10.2).

## 6. Quad faces

The faces of the hexahedra and of the wedges are quadrilaterals of 4 or 8 nodes (and the pyramid has one).
`Solids::FaceShapeFunctions` has the bilinear and the serendipity quadrilateral on $[-1,1]^2$, the corners
counterclockwise from outside, then the mid nodes of the edges 0-1, 1-2, 2-3, 3-0; `FacePressureForces` integrates them
with 2x2 and 3x3 Gauss points (`FacePoints`), exact also for warped and curved faces (the integrand is a polynomial of
degree 2 and 5 in each direction), and its follower stiffness is the one of the triangles. `MarkerNodesSurface` and
`MarkerSuperElementSurface` take faces of 3, 4, 6 or 8 columns; on `MarkerSuperElementSurface` the quadrilaterals are
for the pressure only - `ComputeSurfaceData` and `ClosestSurfacePoint` refuse them, and `Assemble` refuses them with
`patchType = 1`; a quad patch of the contact interface is separate. The load draws its arrow at the centre of the
corners, along the cross product of the diagonals.

**Decision (2026-12-09): one face size per marker.** `faces` stays a rectangular `MatrixI`, so that `NodesPerFace()`
is its number of columns, and a surface of triangles and quadrilaterals - of wedges, pyramids, or a mesh of several
types - is two markers with a load each. `FEMmodel.GetSolidElementFaceNodes(faces, elementSet, nodesPerFace)` takes
the faces of every type and gives one array; for faces of several sizes it refuses without `nodesPerFace`, which
selects the faces of one size. Padding with -1 in one array would have kept one marker per surface, but every user of
`faces` (the drawing of the markers, the patches of the contacts, the Jacobians) would have needed the size per row,
and a pressure on a mixed surface is rare; `FEMmodel.GetSurfaceTriangles()` still splits the quads into triangles for
the drawing and the contacts.

## 7. Migration

- RG15.10.2: the load and `MarkerSuperElementSurface`; `solidFEMPressureTest.py` and `solidFEMLinearStiffnessTest.py`
  move to the load, results to round-off; the parameters of `ObjectSolidFEM` stay until RG15.10.4.
- RG15.10.3: `BodyFixed` on `ObjectFFRF` and `ObjectFFRFreducedOrder`, a new test of a spinning block under pressure
  against `ObjectSolidFEM` with `Follower` (built, #3986).
- RG15.10.4: `MarkerNodesSurface`; `solidPressureTest.py` moves; `pressureFaces`, `pressures`, `followerPressure`
  are removed from both objects without deprecation (new and rarely used, the plan), with the checks in
  `checkPreAssembleConsistenciesObjects.cpp`, `elementFacesStart` and `AddElementPressures` of `ObjectSolidFEM`; a line
  in `docs/manual/revisions.md`. `FEMmodel.GetSolidElementFaces` and the surface sets give the rows of the marker
  instead of `pressureFaces`; their docstrings change with them.
- The convection faces (`convectionFaces` of the thermal elements) stay in the objects.

## 8. Decisions

Decided by the maintainer 2026-12-09:

- `pressureMode` is the enum `exu.PressureMode`, as `DistributedLoadType`.
- No parameter `patches` for now: one marker per loaded region; `patches` may come later if needed.
- The name `MarkerNodesSurface`.
- Each object allows only its intended modes (section 3): `Reference` and `Follower` on the bodies without a floating
  frame, `BodyFixed` only on `ObjectFFRF` and `ObjectFFRFreducedOrder` (small deformation, no follower pressure).
