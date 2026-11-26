# Markers for 3D curves: what is open

The curve, the three curve markers, the curve joints and the tube contacts are built; how they work is in
[docs/dev/internals/curves.md](../internals/curves.md), the user side in the manual (`theoryCurves.md`). This note keeps
what is not built.

## 1. A curve on a plate

`MarkerBeamCurve` takes the beams; the plates have no curve marker. The concept: a curve $(\xi(s), \eta(s))$ in the
local coordinates of the elements of `ObjectANCFThinPlate`, on the mid surface or at an offset along the normal (a
groove, a rail on a shell), over a chain of elements, with the coordinates of the elements of the active segment, as
`MarkerBeamCurve` over the chain of beam elements. The plate is C1 across its elements; a C2 curve needs the B-spline
of points of the plate along the curve, as on the beams, or the element shape (C1) as `elementShape`.

## 2. The interface for the contact module

The single tube contacts follow their closest point locally and use no boxes. A contact module with many curves
(`futureContactModule.md`) needs from the markers, without a second representation: the boxes of the segments, the
coordinate subset of each segment and the curve itself. `EGeometry::Curve::BoundingBox` exists for the rigid curve;
`MarkerBeamCurve` and `MarkerSuperElementCurve` build their segments per evaluation and have no box, and `CMarker` has
no function for a box of a curve segment. Bernstein control points bound a segment for any degree, so the box of a
flexible segment is the box of its 4 control points, linear in the coordinates.

## 3. A planar disc against a curve

The 2D cable contacts (`ObjectContactCircleCable2D`, `ObjectContactFrictionCircleCable2D`) stay on the 2D cable
markers. A disc-curve contact in the plane, on `ObjectJointCurve2D`'s curves and with the friction bookkeeping of the
cable contacts, would serve the planar curves of `MarkerBeamCurve` (`ObjectANCFCable2D`,
`ObjectBeamGeometricallyExact2D`); deferred, without a step. `ObjectJointALEMoving2D` and the contacts on ALE cables
cannot move to the curve markers, which have no ALE velocity.

## 4. The removal of the 3D sliding joint

`ObjectJointSliding` and `MarkerBodyBeamShape` are deprecated and are removed in 1.15, with their C++, test models and
test data; their examples run on `ObjectJointCurve` on `MarkerBeamCurve` (with `elementShape` the results agree to
$10^{-15}$).

## 5. What remains of the general shape markers (#2980)

The curves are served on rigid bodies, beams and superelements, the surfaces on rigid bodies, plates and meshes
(`surfaceMarkers.md` for what is open there); the 2D cable markers are kept. Open: whether volume markers - a point at
varying local coordinates inside a body, with its Jacobians - are needed, or the issue is closed with the curves and
surfaces.

## 6. Possible, not planned

- The arc length as parameter of the splines: on `SplineCurve` $s$ is the chord length, $|\mathbf{r}'|$ differs from 1 by
  up to $6.4 \cdot 10^{-3}$ at 16 points of a circle; it matters only where $s$ is read as arc length (a prescribed $s$, a
  speed along the track).
- An analytic Jacobian for `ObjectContactSphereCurve`, `ObjectContactCurveCurve`, and for `ObjectContactCircleCurve` on
  `MarkerRigidCurve` and `MarkerSuperElementCurve` (their `ComputeCurveJacobianDerivative`); numerical today.
- A quintic (C4) B-spline on the flexible carriers; the markers build cubic segments.
