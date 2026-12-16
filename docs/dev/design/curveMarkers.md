# Markers for 3D curves: what is open

The curve, the three curve markers, the curve joints and the tube contacts are built; how they work is in
[docs/dev/internals/curves.md](../internals/curves.md), the user side in the manual (`theoryCurves.md`). This note keeps
what is not built; what is open for the surfaces is in [docs/dev/internals/surfaces.md](../internals/surfaces.md), section 10.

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

## 3. The curve contacts with 2D bodies: a planar disc against a curve

Evaluated 2026-12-16: would the 3D curve markers and contacts serve 2D bodies, as a second option next to the 2D cable
contacts (`ObjectContactCircleCable2D`, `ObjectContactFrictionCircleCable2D`, on `MarkerBodyCable2DShape`)?

**What works today, without a change.** `MarkerBeamCurve` takes `ObjectANCFCable2D` and
`ObjectBeamGeometricallyExact2D` (the positions of the nodes in $z = 0$, the constant `director` $[0, 0, 1]$, so the
frame turns about $z$ only); `MarkerRigidCurve` takes any rigid marker, also `MarkerBodyRigid` on `ObjectRigidBody2D`;
`ObjectJointCurve2D` uses both (jointCurve2DTest.py). The curve data are 3D: the Jacobians have 3 rows over the planar
coordinates, the $z$ row zero, and the rotation Jacobian of a planar frame acts about $z$ only. The contacts check only
the marker types (a rigid marker, a curve marker), so `ObjectContactSphereCurve`, `ObjectContactCircleCurve` and
`ObjectContactCurveCurve` accept the markers of 2D bodies; for an in-plane geometry the normal, the contact point and the
friction lie in the plane and the $z$ part of the force is zero. Probed with the installed 1.14.450 (scratch scripts, not
in the repository):
- a disc (`ObjectRigidBody2D`, `MarkerBodyRigid`) resting on a clamped beam of 8 elements through
  `ObjectContactCircleCurve` (`circleAxis` $[0, 0, 1]$, tube radius 0.01): the force exactly $m g$ along $y$, $z$ zero;
  the deflection 0.993 (`ObjectANCFCable2D`) and 0.932 (`ObjectBeamGeometricallyExact2D`, linear elements) of the
  clamped beam; the analytic Jacobian of the contact against the numerical one 2e-6 (by the coordinates) and 2e-9 (by
  the velocities), on 27 and 21 coordinates;
- the disc thrown along a beam of 16 `ObjectANCFCable2D` with friction: rolling at $v_0/(1 + I/(mR^2))$ to 7e-6, the
  segment switched from 4 to 9 - with `ObjectContactCircleCurve` and equally with `ObjectContactSphereCurve` with
  curve radius 0 (the sphere as the disc).

**The limits, and what has to be adapted.**
- *A sharp disc on a line.* `ObjectContactCircleCurve` measures the distance from the rim, unsigned: with rim and
  tube radius both 0 the normal is undefined at touching, and a curve point inside the disc gives a positive gap, so a
  penetration is not seen (the static probe was singular). In the plane the disc is `ObjectContactSphereCurve`, whose
  gap $|\mathbf{r} - \mathbf{x}| - R_s - R_c$ is signed; this belongs into the item pages.
- *The $z$ part.* Over planar coordinates the $z$ component of a force is dropped without notice. An out-of-plane
  geometry - `circleAxis` not along $z$, a `MarkerRigidCurve` on a 2D body with segments off $z = 0$, a `director` in
  the plane - gives a wrong gap and a force partly lost. Adaption: a check at Assemble when all markers of the contact
  are on planar carriers, or a parameter `planar` that projects the positions onto $z = 0$ (the "$z$ ignored" of a 2D
  marker), small either way.
- *A wrap* (a belt around a pulley, a cable on a drum). The 3D contacts are point contacts: one closest point per item.
  On a curve that conforms to the circle the closest point is not unique ($g' \to 0$ in the Newton of
  `ClosestCurvePointToCircle`) and one point carries the load of the whole arc. The 2D cable contacts integrate over
  `numberOfContactSegments` straight segments per element, one item per element and pulley. The fitting model exists:
  the contact regions and the integral (Winkler) force of `ObjectContactCurveCircles`
  ([contactCurveCircles.md](../internals/contactCurveCircles.md)), whose curve is rigid, given by `segmentsData` on
  marker 0. Adaption: a curve marker in place of `segmentsData` - the regions on the B-spline segments, the
  coordinates of the segments of the kept regions as the coordinates of the item (rebuilt in `PostNewtonStep` with
  `UpdateLTGLists`, as the segment switch does), the Jacobian through `positionJacobian` and `positionJacobian_s`
  instead of the terms of the frame of marker 0.
- *Sticking.* The 3D contacts have the regularized Coulomb friction of the primitive contacts; the friction cable
  contact has an elastic stick (`frictionStiffness`, the last sticking position per segment), which the creep of a
  belt drive needs. In the plane the sticking position is one curve parameter per region, a data coordinate.
- *ALE.* The curve markers have no ALE velocity: `ObjectALEANCFCable2D` belt drives and `ObjectJointALEMoving2D` stay
  on the 2D cable markers.

| | effort |
|---|---|
| the point contacts with 2D bodies: a test model (disc on `ObjectANCFCable2D` and `ObjectBeamGeometricallyExact2D`, resting and rolling), the sentences on the item pages (`ObjectContactSphereCurve` as the planar disc), the planarity check or `planar` | S, done (#4231): contactCurvePlanarBodiesTest.py, the check at Assemble |
| `ObjectContactCurveCircles` on a curve marker: regions, coordinates and Jacobian of the flexible curve | L |
| the elastic stick per region, on top of it | M |

**Against the 2D cable contacts.** For: one C2 curve over the whole chain instead of a polygon per element (the force
continuous across the elements, no tuning of `numberOfContactSegments`); one item per pulley instead of one per element
and pulley; `ObjectBeamGeometricallyExact2D` gets a circle contact at all (`MarkerBodyCable2DShape` is for the ANCF
cables only); the contact law, impact models and user function of the primitive contacts; the analytic Jacobian of
`ObjectContactCircleCurve` on `MarkerBeamCurve`. Against: a segment depends on 6 nodes, a wider coupling than one
element; the segment is a state switched after a converged step, so a disc that passes several segments in a step
repeats it; no wrap and no stick without the L and M parts; no ALE.

**Recommendation.** Now, as one small step: *"The 3D curve contacts with 2D bodies: a test of a disc on planar beams,
the item pages, a check of the planar geometry"* (S); it gives the GE2D beams a disc contact and documents what already
works. Later, when a belt drive on a non-ALE cable needs it: *"ObjectContactCurveCircles on a curve marker: wrap
contact of flexible curves with the contact regions"* (L, with the elastic stick M). The 2D cable contacts stay, for the
ALE belts and as the established belt-drive model.

## 4. Possible, not planned

- The arc length as parameter of the splines: on `SplineCurve` $s$ is the chord length, $|\mathbf{r}'|$ differs from 1 by
  up to $6.4 \cdot 10^{-3}$ at 16 points of a circle; it matters only where $s$ is read as arc length (a prescribed $s$, a
  speed along the track).
- An analytic Jacobian for `ObjectContactSphereCurve`, `ObjectContactCurveCurve`, and for `ObjectContactCircleCurve` on
  `MarkerRigidCurve` and `MarkerSuperElementCurve` (their `ComputeCurveJacobianDerivative`); numerical today.
- A quintic (C4) B-spline on the flexible carriers; the markers build cubic segments.
