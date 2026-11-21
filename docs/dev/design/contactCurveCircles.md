# ObjectContactCurveCircles and roller chain drives

The evaluation of revision2026c steps RG9.15.1 (`ObjectContactCurveCircles` finalized for 1.14, with the polynomial
segments) and RG9.16.1 (roller chain drives: the sprocket, its drawing, the initialization of a chain; #2106). The 3D
successor of the item, a tube along a space curve against spheres, is part of RG23 (`curveMarkers.md`).

## 1. The request

Maintainer 2026-11-21:

- finalize `ObjectContactCurveCircles` before 1.14, in particular the polynomial enhancements of the linear segments;
  add representative tests and analyse whether it does what is expected;
- as its test case, improved chain drives: a function or class in `exudyn.machines` for the geometry of a roller chain
  sprocket (the circular seating and the outer profile), with a graphics function, like the involute gears; the chain
  example adapted; graphics of the chain links; a simple function or class to initialize chain drives, like the reeving
  system of the ANCF cables, but with a slack section, since a chain of rigid links cannot be pretensioned to its
  length like a belt - with a recommendation.

## 2. What the item does now

`definitions/itemDefsObjects.py` (the definition, marked "REQUIRES FURTHER TESTING"),
`src/ImplObjects/CObjectContactCurveCircles.cpp`:

- straight 2D segments `segmentsData` $[x_0, y_0, x_1, y_1]$ in the frame of the rigid marker 0, circles at the
  rigid markers $1 \ldots n_c$ with `circlesRadii`; a data node of 3 values per segment (the circle in contact, the gap,
  the tangential velocity), updated in `PostNewtonStep`;
- the search: all circles against all segments, the shortest distance to the segment with its end points; each
  segment keeps the circle of the smallest gap; a warning if two circles touch one segment;
- the force: `contactModel` 0, the penalty force times the segment length; 1, the integral of the penetration over the
  part of the segment inside the circle (line-circle intersection, 3-point Lobatto); damping; regularized Coulomb
  friction (#2867) without a stick state, and without a torque on the body of the circle;
- the Jacobian numerical (none in the item), over the coordinates of the curve's body and of all circle bodies;
- `polynomialData` (slopes per segment end, a cubic normal deflection of the segment): computed in
  `ComputePolynomials` for 2 coefficients, the quintic branch empty, used only in the drawing; the contact parts are
  commented out with the remark that overlapping areas and the distance field are open; and `CheckPreAssembleConsistency`
  refuses any non-empty `polynomialData`, so even the drawing cannot be reached. #2017 (polynomial enhancements) was
  closed as decided against.

Users: the MiniExample (a circle at rest on a segment), `contactCurveExample.py` (a pin in a curve of 64 points and a
pin in a bucket), `contactCurveCirclesFrictionTest.py` (a sliding circle against $v_0 - \mu g t$), the examples
`chainDriveExample.py`, `camFollowerExample.py`, `contactCurveWithLongCurve.py`, `contactCurvePolynomial.py` (its
polynomial data commented out).

### 2.1 Found

1. **The Jacobian of the circle markers** (`ComputeODE2LHS`): the force on circle $i$ is projected with the position
   Jacobian of marker 1 for every circle, `GetMarkerData(1).positionJacobian`, instead of marker $1 + i$. The result is
   right only while all circle markers have equal Jacobians - markers at the reference point of bodies of the same type,
   as in the chain example. A circle marker with a local position on a rotating body, or on a flexible body, gets wrong
   generalized forces. A bug, to be fixed first, with a test of circles at offset markers.
2. The contact side is described twice, differently: the parameter says the exterior is on the right of the segment,
   the MiniExample "to the left of 1->0".
3. The friction force gives no torque on the body of the circle (commented out); for rollers turning on their pins
   this does not matter, for a wheel sliding on a curve it does.
4. Cost: the double loop over circles and segments is inside every evaluation of the numerical Jacobian, whose columns
   are the coordinates of all circle bodies: a chain of 60 links against a sprocket of 64 segments evaluates
   $60 \cdot 64$ distances for each of about $3 \cdot 60$ columns per Jacobian. An analytic Jacobian (the force of a
   segment depends on one circle's position and velocity, and on the curve's frame) and a box filter (the bounding
   circle of the curve, and of each segment) are the remedies, to be measured on the chain.
5. The flag `UpdateJacobian` of `PostNewtonStep` is read by no solver (#3574).

## 3. The polynomial segments

**Geometry.** A segment keeps its chord from $\mathbf{p}_0$ to $\mathbf{p}_1$, of length $c$, with the local coordinate
$x \in [0, c]$ along it, and gets a normal deflection $w(x)$:

- cubic: $w(0) = w(c) = 0$, $w'(0) = \alpha_0$, $w'(c) = \alpha_1$ - the slopes at the ends (what `ComputePolynomials`
  implements);
- quintic: in addition $w''(0) = \beta_0$, $w''(c) = \beta_1$ - the curvatures at the ends (approximately, for small
  slopes).

A curve of such segments is C1 when the slopes of adjacent segments agree in the global direction, and approximately
C2 with the quintic. A circle of radius $r$ is approximated with 4-8 segments where it needs 30-60 straight ones - the
sprocket profile of section 4 is arcs of circles.

**The closest point.** The distance of a circle centre $(x_c, y_c)$ (in the frame of the chord) to the segment is
stationary where $(x - x_c) + (w(x) - y_c)\, w'(x) = 0$: a polynomial of degree 5 for the cubic and 9 for the quintic,
whose real roots in $[0, c]$ and the two end points are the candidates. `EXUmath::PolynomialRoots` exists
(GeneralContact uses it for the ANCF cable in 2D); no local Newton iteration, no failure to record. The gap is the
distance minus $r$, the normal the direction from the closest point to the centre - continuous along the curve.

**The overlap at the joints.** Each segment finds its own closest point; at a joint of two segments both may find the
common end point for the same circle, and on a convex curve both are in contact - the force counted twice. With the
polynomial segments the item uses one contact point per circle, at the closest point over the segments near it: the
end point belongs to one segment only, and a segment whose closest point is its end point leaves the contact to the
neighbour whose interior holds it. For a curve that is C1 this gives a force that is continuous along the curve.
Where the circle is larger than a concave part of the curve, two contact points are real and both stay. The
penetration integral (model 1) stays for straight segments; for polynomial segments it needs the roots of a
polynomial of degree 6 per circle and segment, and the point contact is recommended (a new `contactModel` value).

## 4. Roller chain drives

### 4.1 The sprocket: `machines.RollerChainSprocket`

The tooth form of ISO 606 (the formulas from secondary sources, to be checked against the standard; $p$ the pitch,
$d_1$ the roller diameter, $z$ the number of teeth, lengths in mm):

| quantity | formula |
|---|---|
| pitch diameter | $d = p / \sin(180^\circ / z)$ |
| root diameter | $d_f = d - d_1$ |
| tip diameter | $d + p(1 - 1.6/z) - d_1 \le d_a \le d + 1.25 p - d_1$ |
| roller seating radius | $0.505\, d_1 \le r_i \le 0.505\, d_1 + 0.069\, d_1^{1/3}$ |
| roller seating angle | $120^\circ - 90^\circ/z \le \alpha \le 140^\circ - 90^\circ/z$ |
| tooth flank radius | $0.12\, d_1 (z + 2) \le r_e \le 0.008\, d_1 (z^2 + 180)$ |

The profile per tooth gap: the seating arc of radius $r_i$ about the pitch point over the angle $\alpha$, the flank
arcs of radius $r_e$ tangent to it, cut at the tip diameter. Which minimum and maximum values form the "minimum" and
the "maximum" tooth gap was paired differently in the sources; the standard decides.

Recommended, following `InvoluteGear`:

- `machines.RollerChainSprocket(pitch, nTeeth, rollerDiameter, profile='mean', ...)`: the radii and angles as
  attributes, `GenerateProfile(pointsPerArc)` the closed outline as points, `GenerateSegments(polynomial=True)` the
  `segmentsData` (and `polynomialData`) for `ObjectContactCurveCircles` with the contact side right, a seating arc and
  each flank as one or two polynomial segments (section 3);
- `graphics.RollerChainSprocket(sprocket, width, centerPoint, rotationMatrix, boreRadius, color, ...)` like
  `graphics.InvoluteGear`, by `SolidExtrusion`;
- `graphics.RollerChainLink(pitch, rollerDiameter, plate dimensions, inner=True, ...)`: the plates, pins and rollers of
  the inner and the outer links, moved from `chainDriveExample.py` (`GraphicsChainPlate`, `GraphicsChainLink`) into the
  library.

### 4.2 Initializing a chain drive: `machines.RollerChainDrive`

A belt of ANCF elements is built along the reeving curve and pretensioned by its reference strain. A chain of rigid
links has an integer number of links of the pitch length, and its pins must sit in the seats of the teeth: the length
of a taut path is not a multiple of the pitch, and the sprockets have phases.

Recommended algorithm (the sprockets in order around the chain, each with its side as in `CreateReevingCurve`):

1. The pitch circles and their common tangents give the taut length $L$ (the reeving curve on the pitch circles), and
   the number of links $n = \lceil L / p \rceil$, rounded up to an even number unless given (an odd number needs an
   offset link).
2. On the first sprocket the pins sit in the seats of its phase (given, default 0). A **tight span** from the last
   seated pin of a sprocket to the first of the next is a straight run of $m$ links: the phase of the next sprocket is
   the root of a 1D equation that puts a seat at the distance $m\,p$ from the departing pin - the polygon effect
   included, the pins exactly on the pitch polygons.
3. The **slack span** (by default the last one, back to the first sprocket) takes the remaining links: $N$ links
   between two fixed pins at a distance $d < N p$, on a circular arc of equal chords $p$ - the radius $R$ the root of
   $2 R \sin(N \arcsin(p / (2R))) = d$ -, bulging to the side given (outwards or downwards); checked against the
   sprockets. A kink of two straight runs (#2106) is the alternative; the arc has no sharp angle.
4. Alternatively, for two sprockets: the centre distance adjusted to the integer chain length (the inverse of the
   chain length formula), all spans taut; or the position of a tensioner given by the remaining length.

The constraints of the joints are then satisfied exactly at the start, the rollers in their seats; the drive starts
from rest with a ramp of the driving speed (the example's driven sprocket), so that no consistent initial velocities
are needed.

**A class**, `machines.RollerChainDrive(sprockets, pitch, nLinks=None, slackSpan=-1, slackSide=..., ...)`: the
constructor computes the poses of the links, the phases of the sprockets, the number of links and the slack; a method
`CreateItems(mbs, sprocketMarkers, linkMass, linkInertia, contactStiffness, contactDamping, friction, graphics...)`
creates the links (rigid bodies in 2D), the revolute joints, one `ObjectContactCurveCircles` per sprocket with the
rollers as circles, and returns the item numbers. A class, like `InvoluteGear`, because the geometry is needed before
and after the items are created (the phases for the sprocket bodies, the poses for sensors and drawings); a function
`CreateRollerChainDrive` with a returned dict would serve as well but must return all of it.

### 4.3 The chain example and the test

- `chainDriveExample.py` rebuilt on these functions: two or three sprockets, a tensioner, the ISO profile, drawn.
- A test model of the **polygon effect**: a driver at constant speed $\omega$, a short tight span: the speed of the
  span varies between $\omega r_p \cos(\pi/z)$ and $\omega r_p$ with the tooth frequency $z \omega / 2\pi$ - analytic, checked
  with stiff contacts; the mean transmission ratio $z_2 / z_1$.

## 5. Representative tests of the item

| test | checks |
|---|---|
| circles on offset markers of a rotating body | the Jacobian bug of section 2.1 |
| the item's Jacobian against central differences (test_systemJacobians.py) | the analytic Jacobian, once written |
| a circle rolling without friction through a C1 polynomial bowl | energy conserved within the penalty; no force jump at the joints of segments |
| a circle at rest on a cubic bump | the static gap at the analytic closest point |
| a cam follower with a known cam (a circular eccentric) | the follower lift against the analytic lift |
| the polygon effect of section 4.3 | the chain on the item |

## 6. Sub-steps

RG9.15 (`ObjectContactCurveCircles` finalized):

| step | content |
|---|---|
| RG9.15.1 | this evaluation |
| RG9.15.2 | the fixes: the Jacobian of the circle markers, the contact side in the description, the friction torque on the circle body; tests of offset circle markers and of the Jacobian |
| RG9.15.3 | the polynomial segments: cubic and quintic, the closest point by the polynomial roots, one contact point per circle, the pre-assemble check accepting them, the drawing; the tests of section 5 |
| RG9.15.4 | the analytic Jacobian and the box filter, measured on the chain; the remark "requires further testing" removed when the tests pass |

RG9.16 (roller chain drives, #2106):

| step | content |
|---|---|
| RG9.16.1 | this recommendation |
| RG9.16.2 | `machines.RollerChainSprocket` (ISO 606 checked against the standard), `graphics.RollerChainSprocket`, `graphics.RollerChainLink` |
| RG9.16.3 | `machines.RollerChainDrive`: the poses, the phases, the slack span, the alternatives; `CreateItems` |
| RG9.16.4 | `chainDriveExample.py` rebuilt; the test model of the polygon effect |

Questions to the maintainer:

1. Point contact at the closest point for polynomial segments (the penetration integral only for straight ones) - agreed?
2. A class `RollerChainDrive` (recommended) or a function with a dict?
3. The slack span on a circular arc (recommended) or with a kink, as #2106 says?
4. Is the text of ISO 606 at hand, to check the tooth form? Otherwise the formulas of section 4.1 are used as found,
   marked as such in the docstring.
