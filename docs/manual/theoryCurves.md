(sec-theory-curves)=
# Curves in space

The curve markers put a curve in space on a body, rigid or deformable, and joints and contacts evaluate it at a
varying curve parameter $s$: a bead on a wire, a car on a track, a sleeve on a cable, a ball on a tube. This section
explains how a curve is built, which frame it carries, how smooth it must be for a use, how the markers put it on
bodies and how their users pass from one segment to the next. The items themselves are described on their pages:

| item | what it is |
|---|---|
| [](#sec-item-markerrigidcurve) | a curve fixed in the frame of a rigid marker - rigid bodies, rigid nodes, links of a kinematic tree, the frame of a superelement |
| [](#sec-item-markerbeamcurve) | the curve along a chain of beam elements, which deforms with the beam |
| [](#sec-item-markersuperelementcurve) | the curve through points embedded in a superelement - `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectSolidFEM`, `ObjectGenericODE2` |
| [](#sec-item-objectjointcurve) | a point or a rigid body guided along a curve, with the curve parameter as a coordinate of the joint |
| [](#sec-item-objectjointcurve2d) | the same in the plane $z = 0$, with 2 position equations and the rotation about $z$, for 2D bodies on planar curves, e.g. on `ObjectANCFCable2D` or `ObjectBeamGeometricallyExact2D` |
| [](#sec-item-objectcontactspherecurve) | a penalty contact of a sphere with a tube, a curve with a radius |
| [](#sec-item-objectcontactcirclecurve) | a penalty contact of a circle of a rigid marker, a wheel or a roller, with a tube |
| [](#sec-item-objectcontactcurvecurve) | a penalty contact of two tubes, point contact where they cross, line contact where they are nearly parallel, with friction |

The example `curveMarkersDemo.py` shows the three kinds of carriers together, with the problems of this section;
`rollerCoaster.py` runs a car around a track with its rotations locked to the frame of the curve, `rollerCoasterFlexible.py`
the same car on the track built of geometrically exact beams on posts, which sag under the car.

## Segments and the curve parameter

A curve is a chain of segments: segment $i$ covers $s \in [s_i,\, s_i + L_i]$, starting at $s = 0$. It is stored as a
matrix with one row per segment, which the functions of `exudyn.curves` ([](#sec-module-curves)) write and the
markers and `exudyn.cUtilities.Curve` ([](#sec-cutilities-curve)) take. There are two kinds of segments:

- **polynomial** segments, cubic or quintic, in Bernstein form,
  $\rv(s) = \sum_{l=0}^{n} B_l^n(u)\, \bv_l$ with $u = (s - s_i)/L_i$: the segment lies in the convex hull of its
  control points $\bv_l$, which gives its bounding box;
- **screw** segments, whose frame turns about a constant curvature vector as $s$ grows: lines, circular arcs and
  helices, exact in position, frame, curvature and torsion.

A segment is evaluated also beyond its ends, the polynomial or the screw continued; the users need this, see below.
On screw segments $s$ is the arc length, on the splines of `SplineCurve` the length of the chords between the points,
which is close to it. Nothing requires the arc length: the joint takes $\rv' = \partial \rv / \partial s$ as it is,
and a point moving along the curve has the speed $|\rv'|\, \dot s$.

| function of `exudyn.curves` | gives | at the joints |
|---|---|---|
| `LineSegment`, `ArcSegment`, `HelixSegment` | screw segments, exact | C1, if chained with the same tangent; the curvature jumps from a line into an arc |
| `HermiteSegment` | a cubic from the positions and the tangents at both ends; a quintic with the second derivatives | C1; C2 with the second derivatives |
| `TransitionSegment` | a quintic from the end of one curve to the start of another, with the position, the tangent and the curvature of both - the role of the clothoid in track design | C2 |
| `SplineCurve` | a spline through points, cubic or quintic, open with natural ends or closed and periodic | C2 (cubic), C4 (quintic) |
| `RotationMinimizingDirectors` | directors along points without a twist about the tangent | |
| `CurveMatrix`, `CurveState` | the matrix of a list of segments; the curve at its end, for the next segment | |

A cubic segment approximates a quarter circle within $2.7 \cdot 10^{-4}$ of its radius, a 45 degree arc within about
$4 \cdot 10^{-6}$; the screw segments are exact. `Curve.JointJump(segment, derivative)` gives the jump of $\rv$, $\rv'$,
$\rv''$ or $\rv'''$ at the end of a segment, so the continuity of a curve can be checked before it is used. A line
into an arc of radius 1, directly and through a transition of length 0.5:

```python
import numpy as np
import exudyn.curves as curves
from exudyn.cUtilities import Curve
from exudyn import cMath

line = curves.LineSegment([0, 0, 0], [1, 0, 0], normal=[0, 1, 0])
arc = curves.ArcSegment(start=[1, 0, 0], tangent=[1, 0, 0], normal=[0, 1, 0], radius=1, angle=np.pi/2)
print(Curve(curves.CurveMatrix([line, arc])).JointJump(0, 2))  #1: the curvature jumps from 0 to 1

#the arc moved to where a clothoid of length 0.5 would end: its tangent turned by 0.25
a = 0.25
arc2 = curves.ArcSegment(start=[1.4969, 0.0417, 0], tangent=[cMath.cos(a), cMath.sin(a), 0],
                         normal=[-cMath.sin(a), cMath.cos(a), 0], radius=1, angle=np.pi/2 - a)
transition = curves.TransitionSegment(curves.CurveState(line), curves.CurveState(arc2, s=0.), length=0.5)
track = Curve(curves.CurveMatrix([line, transition, arc2]))
print(track.JointJump(0, 2), track.JointJump(1, 2))  #both about 1e-13: C2
```

### Curves built piece by piece

`curves.CurveBuilder` builds the matrix of the segments as a row of pieces, each starting where the previous one ends,
with its position, tangent and director: `Line`, `Twist` (the director turned about the tangent along a straight
piece), `Arc` (towards the director turned by `bank`), `Helix`, `Transition` (from the current curvature to that of a
radius over a length, with the curvature changing as along a clothoid, so that a line and an arc join C2), `Points` (a
C2 spline through points, or through the positions and frames of homogeneous transformations), `Function` (a curve
$\rv(t)$, also with `exu.symbolic` functions, as a spline in the arc length within a tolerance, which `deviations`
records) and `Close`. The director follows the pieces without twist unless `up`, frames or a twist are given.
`Segments()` gives the matrix for the curve markers, and `beams.GenerateBeamElementsAlongCurve` turns the curve into
beam elements of any type, stress-free in the curved reference configuration, with the curve marker on request. The
track of the example above:

```python
import numpy as np
import exudyn.curves as curves

c = curves.CurveBuilder(position=[0, 0, 0], tangent=[1, 0, 0], up=[0, 0, 1])
c.Line(1.).Transition(0.5, radius=1., bank=-np.pi/2).Arc(radius=1., angle=np.pi/2 - 0.25, bank=-np.pi/2) #to the left, +y
segments = c.Segments() #for MarkerRigidCurve, MarkerBeamCurve or GenerateBeamElementsAlongCurve
```

## The frame: the tangent and a director

The frame of a curve is $\Cm(s) = [\cv_0,\, \cv_1,\, \cv_2]$: the unit tangent $\cv_0$, the normal $\cv_1$, the unit
part of a **director** $\dv(s)$ normal to the tangent, and the binormal $\cv_2 = \cv_0 \times \cv_1$. Along the curve it
turns with the curvature vector $\tkappa$, $\cv_k' = \tkappa \times \cv_k$. The director is a second field of the curve,
interpolated as the position: given at the points of `SplineCurve` (`directors`), at the ends of a `HermiteSegment`,
or, if none is given, the rotation-minimizing director, which does not turn about the tangent. On a screw segment the
frame is that of the screw. A banked track is a director turned about the tangent, as in `rollerCoaster.py`. The
Frenet frame is not used: it is undefined where the curvature vanishes, on every straight part, and it needs one more
derivative of the curve.

## How smooth a curve must be

A joint or contact on a curve needs some derivatives of it to be continuous; where they jump, its forces jump:

| use | needs | so the curve must be |
|---|---|---|
| a point on the curve | $\rv$ and $\rv'$ | C1: otherwise the force jumps at a corner |
| a continuous force on the point at speed | $\rv''$, the normal acceleration $\dot s^2 \rv''$ | C2 |
| a body with its rotations locked to the frame, continuous angular velocity | $\tomega = \dot s\, \tkappa$, from $\rv''$ | C2 |
| continuous angular acceleration (the jerk felt in a roller coaster) | $\rv'''$ | C3, a quintic spline |

A track of lines and arcs alone is C1: the curvature jumps where a line meets an arc, and with it the force on a car
at speed. The implicit solvers of Exudyn follow such a jump, but they ring after it: the force of the joint oscillates
over a few steps. In `curveMarkersDemo.py`, a bead slides through a valley on a C1 wire and on a C2 wire through the
same points; at the points of the C1 wire its force jumps and rings, on the C2 wire it is smooth.

## The three markers

| marker | carrier | the curve | the coordinates of a segment |
|---|---|---|---|
| `MarkerRigidCurve` | any rigid marker | given in the frame of that marker | those of the marker underneath |
| `MarkerBeamCurve` | a chain of `ObjectANCFCable`, `ObjectANCFCable2D`, `ObjectANCFBeam` (2 or 3 nodes), `ObjectBeamGeometricallyExact` or `ObjectBeamGeometricallyExact2D` elements, open or closed | the cubic B-spline of the nodal positions - on the 3D beams of a point of the cross section, the frame from the cross sections -, or an exact reference curve plus the B-spline of the nodal displacements | those of the 6 nodes nearest to the segment |
| `MarkerSuperElementCurve` | `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectSolidFEM`, `ObjectGenericODE2` | the cubic B-spline through samples, each a weighted mean of mesh nodes, or an exact reference curve in the body frame plus the B-spline of the displacements of the samples | on meshes the frame and the mesh nodes of the samples near the segment; on `ObjectFFRFreducedOrder` the frame and all modal coordinates |

A rigid curve is evaluated once in the marker frame and moved with it, the cheapest of the three. On a flexible
carrier the curve is built from the coordinates and is curvature continuous (C2) across the elements, while the
carrier itself is only C1 (the cable) or C0 (a mesh, the 3D beams): the B-spline smooths the field of the elements.
On `ObjectANCFBeam` and `ObjectBeamGeometricallyExact` the director of the curve is the B-spline of the $y$-axes of the
nodal cross sections, so that the frame turns with the twist of the beam, and `sectionOffset` moves the curve to a point
of the cross section - a rail on the surface of the beam. It is a
quasi-interpolant, which passes the nodes or samples within $O(h^4)$ of the element length $h$ where the deformation is
smooth, and within $O(h^2)$ times the jump of the curvature where the carrier has a kink. The curve adds no stiffness to
the body: a guided point lies on the smoothed curve, slightly off the element field, and its force reaches the
coordinates of the neighbouring elements as well. `FEMinterface.CurveSamples` embeds a curve in a mesh; the samples
should be about as far apart as the elements are large, as a curve through denser samples follows the kinks of the
element field.

`ObjectANCFBeam`, `ObjectBeamGeometricallyExact` and the plates have no curve marker.

## The segment as a state of the user

A curve marker has no state: its user - a joint or a contact - passes a segment together with $s$, and the marker
evaluates that segment, also beyond its ends. The **active segment** is a state of the user, kept in its data node
(`NodeGenericData`: the segment and $s$, initially -1 for the segment that contains the initial $s$). It does not change
during the Newton iterations of a step, as a segment that changed with $s$ inside the iterations would change the
equations, and on a flexible carrier their coordinates, between two iterations, which does not converge. After a step
has converged, the user switches the segment in its `PostNewtonStep`, when $s$ has left the segment by more than
`segmentHysteresis`:

- it sets the segment that contains $s$, also several segments further (`ObjectJointCurve` records a jump over more than
  one segment as `segmentJump` in `exudyn.diagnostics.itemWarnings`);
- on a curve whose coordinates depend on the segment (`MarkerBeamCurve`, `MarkerSuperElementCurve` on meshes) it asks
  the solver to update its coordinates, which also changes the sparsity pattern of the system matrix;
- it returns the distance between the old and the new segment at $s$ as the error of the step.

**The error of a switching step.** The step in which $s$ leaves a segment is solved on the old segment, continued
beyond its end, and its result is then read on the new segment. The two differ by the continuation error: on a C2
curve about $|\Delta \rv'''|\, \Delta s^3/6$, with the jump $\Delta \rv'''$ at the end of the segment and the distance
$\Delta s$ that $s$ went beyond it, on a C1 curve about $|\Delta \rv''|\, \Delta s^2/2$. In that step the point is off
the curve by this much, and the next step, solved on the new segment, brings it back. The error does not depend on
the Newton tolerance. The solver repeats the step on the new segment if the returned error is above
`timeIntegration.discontinuous.iterationTolerance`, whose default of 1 does not do it; a tolerance below the
continuation error, e.g. $10^{-10}$, removes it, at the cost of one more step per switch. `curveMarkersDemo.py` measures
both: with the default the largest constraint errors, those of the switching steps, are $7 \cdot 10^{-7}$ on the C1
wire and $1.6 \cdot 10^{-9}$ on the C2 wire, with the tolerance $10^{-10}$ they are $2 \cdot 10^{-12}$ and
$7 \cdot 10^{-11}$.

The joint is an algebraic constraint and needs an implicit solver or the static solver; the contact is a penalty force
and works with the explicit solvers as well.

## The closest points of the contacts

`ObjectContactSphereCurve` acts at the point of the curve closest to the center $\pv$ of the sphere, the root of
$(\rv(s) - \pv)^\mathrm{T} \rv'(s) = 0$. It is found by a local Newton iteration on the active segment, started from $s$
of the last step, with the step limited to the distance of the sphere from the curve, downhill where the second
derivative is not positive, and $s$ clamped to the ends of an open curve. The closest point is followed, not searched:

- the initial $s$ in the data node must be near the closest point of the start, so that the iteration finds this one
  and not another local one - `Curve.ClosestPoint` or a scan over points of the curve gives it;
- where the closest point is not unique - the center of a sphere on the axis of a circular arc - the iteration may
  take any of them;
- an iteration that does not converge is recorded as `closestPoint` in `exudyn.diagnostics.localIterations`, see
  [](#sec-solver-diagnostics), and the contact continues with the last iterate.

`ObjectContactCurveCurve` minimizes the distance $\frac{1}{2}|\rv_1(s_1) - \rv_0(s_0)|^2$ of two curves by a Newton
iteration in both parameters, on their active segments, with the same step limits; both initial parameters must be
near the closest points. Where the two curves cross at a large angle, the closest points are unique and the contact
acts there as a point contact. Where they are nearly parallel, the Hessian of the distance is nearly singular and the
closest points are not unique: the iteration then keeps the point on curve 0 and finds the point of curve 1 closest to
it, and the contact is a line contact along a window of curve 0, `lineContactLength`, whose points are projected on
curve 1 each. Between the angles `lineContactAngle` and `pointContactAngle` the two are blended. A failure is recorded
as `closestPoints`.

**Impacts.** When a contact closes within a step, the tube contacts recommend the step that ends at the instant of
contact, the gap at the start of the step over its rate, and the step is repeated with it. With a constant step
(`timeIntegration.adaptiveStep = False`) the solver stops there, and with several flexible bodies hitting each other
the steps become small and many. With `timeIntegration.discontinuous.useRecommendedStepSize = False` the steps are
kept and the discontinuous iteration of the step switches the contact, at the price of the penetration within one
step; `flexibleBeamsFalling.py` runs so.

## What a run tells

- `exudyn.diagnostics` counts the closest points that did not converge and the joints that passed more than one
  segment in a step; `exu.diagnostics.Summary()` after a run, see [](#sec-solver-diagnostics).
- The output `SlidingCoordinate` of the joint and of the sphere contact is $s$, the output `Coordinates` of the
  contact of two tubes the two parameters of its closest points. The output `Position` of the joint is the
  point of the curve, so its distance from the guided point is the constraint error; that of the contact is the
  contact point, and `Distance` its gap.
- `mbs.GetMarkerCurveOutput` evaluates a curve marker from Python at any $s$, with its frame, curvature, velocities and,
  in the current configuration, its Jacobians and the coordinates of the segment.
