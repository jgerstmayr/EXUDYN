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
2. The contact side is described twice in different words: the parameter says the exterior is on the right of
   $\mathbf{p}_0 \to \mathbf{p}_1$, the MiniExample "to the left of 1->0" - the same side, now said alike.
3. The friction force gives no torque on the body of the circle (commented out); for rollers turning on their pins
   this does not matter, for a wheel sliding on a curve it does.
4. Cost: the double loop over circles and segments is inside every evaluation of the numerical Jacobian, whose columns
   are the coordinates of all circle bodies: a chain of 60 links against a sprocket of 64 segments evaluates
   $60 \cdot 64$ distances for each of about $3 \cdot 60$ columns per Jacobian. An analytic Jacobian (the force of a
   segment depends on one circle's position and velocity, and on the curve's frame) and a box filter (the bounding
   circle of the curve, and of each segment) are the remedies, to be measured on the chain. Done in RG9.15.4 (#3635):
   the forces of each circle on its kept regions by automatic differentiation by its 8 local inputs (centre position
   and velocity, angular velocity of the circle body, velocity and angular velocity of marker 0), the chain rule through
   the markers, with the turning of the frame of marker 0, $\partial \mathbf{v} / \partial \mathbf{q}$ and the derivatives of the
   marker Jacobians, as triplets of the circles in contact; in the point model the deepest point moves with the circle,
   $\partial \mathbf{r} / \partial \mathbf{p}_c = \mathbf{t}\mathbf{t}^T / (1 - d\,\kappa)$, $\kappa$ the curvature towards the centre. Measured
   on `chainDriveExample.py`, 1 s (10000 steps): a Jacobian 2.1 ms before, 29 $\mu$s after; modified Newton 4.62 s to
   2.71 s; full Newton 16 times faster; the post Newton step 0.80 s to 0.18 s by the bounding circle of the curve and the
   segments made once. The Newton iterations per step do not change (5.6 with modified Newton); the stall near 1e-9 at
   rest is gone, the tests run at the default tolerance.
5. The flag `UpdateJacobian` of `PostNewtonStep` is read by no solver (#3574).

## 3. The polynomial segments and one contact model for all segments

Maintainer 2026-11-21: a point contact at the closest point would be a rough approximation - a circle against a line
and a circle in an arc of a slightly larger radius (the roller in its seat) give the same point force; the item was
not used much, so it may be revised without a major deprecation; if the model changes, then for all segments the same,
with a clear concept, and multiple contacts included.

### 3.1 The geometry

A segment keeps its chord from $\mathbf{p}_0$ to $\mathbf{p}_1$, of length $c$, with the local coordinate
$x \in [0, c]$ along it, and gets a normal deflection $w(x)$:

- straight: $w = 0$;
- cubic: $w(0) = w(c) = 0$, $w'(0) = \alpha_0$, $w'(c) = \alpha_1$ - the slopes at the ends (what `ComputePolynomials`
  implements);
- quintic: in addition $w''(0) = \beta_0$, $w''(c) = \beta_1$ - the curvatures at the ends (approximately, for small
  slopes).

A curve of such segments is C1 when the slopes of adjacent segments agree in the global direction, and approximately
C2 with the quintic. A circle is approximated with 4-8 segments where it needs 30-60 straight ones - the sprocket
profile of section 4 is arcs of circles.

### 3.2 What the item computes, step by step

For each circle $i$ (centre $\mathbf{c}_i$, radius $R_i$, given by its marker) and each segment $j$ of the curve, in
the frame of marker 0. Steps 1 and 2 find the contact regions; they run in `PostNewtonStep` and at the start of a
step, and the regions are kept in the data coordinates during the Newton iteration (section 3.4). Steps 3-5 run at
every evaluation of the forces, on the kept regions:

1. **Filter.** The segment has a bounding circle (its chord midpoint, radius $c/2 + \max|w|$). If it does not overlap
   the circle, the pair is skipped.
2. **Where the segment is inside the circle.** The points of the segment inside the circle are those with
   $|\mathbf{r}(x) - \mathbf{c}_i| < R_i$. The ends of these intervals are the roots in $[0, c]$ of
   $(x - x_c)^2 + (w(x) - y_c)^2 - R_i^2$, a polynomial of degree 2 (straight), 6 (cubic) or 10 (quintic), found by
   `EXUmath::PolynomialRoots` without an iteration. There may be no interval, one, or several (a wavy segment).
3. **The penetration along an interval.** A point $\mathbf{r}(s)$ of the segment inside the circle has the penetration
   $\delta(s) = R_i - |\mathbf{r}(s) - \mathbf{c}_i| > 0$, its depth inside the circle, measured radially to the circle,
   with the direction $\mathbf{e}(s) = (\mathbf{c}_i - \mathbf{r}(s)) / |\mathbf{c}_i - \mathbf{r}(s)|$ that pushes the circle
   out. $\delta$ is zero at the ends of each interval and largest inside it.
4. **The force**, by the contact model of section 3.3, acts on the circle in the direction $\mathbf{e}$ and on the curve
   body as the opposite force at the curve points; damping and friction are added at the same points.
5. **The sums.** The forces on circle $i$ are summed over all segments and intervals; the forces on the curve body are
   summed over all circles, with their torque about the origin of marker 0. Every interval on every segment counts, so
   multiple contacts need nothing special: a roller touching both flanks of a tooth gap, two rollers on one long
   segment, a circle across a joint of two segments - there the two segments each integrate their own part of the
   curve, so nothing is counted twice.

### 3.3 The two contact models

| `contactModel` | the force | `contactStiffness` | for |
|---|---|---|---|
| 1, **integral** (recommended, the default) | $\mathbf{f}_i = \int (k\,\delta + d\,\dot\delta)\, \mathbf{e} \, \mathrm{d}s$ over the intervals, by Gauss-Legendre with `numberOfIntegrationPoints` (default 4) per interval | $k$ per length of curve, N/m$^2$ | a bedding of springs along the curve |
| 2, **point** | $\mathbf{f}_i = (k\,\delta_{\max} + d\,\dot\delta_{\max})\, \mathbf{e}$ at the deepest point of each contact region | $k$ of the point, N/m | a discrete contact stiffness |

**The integral model** is the potential $E = \frac{k}{2}\int \delta^2\,\mathrm{d}s$ of a Winkler bedding along the curve.

- **Conformal contact:** a roller of radius $R$ pressed by $u$ into a seat of radius $r_1 = 1.01\,R$ touches the seat
  over a long arc with small penetrations, and the force is the integral over that arc. The stiffness thus grows with
  the length in contact, as in the real seat.
- **Smoothness:** $\delta$ vanishes at the interval ends, so the force rises from zero when contact starts, and is
  continuous along the curve, across joints and across corners of straight segments. Today's model 1 takes the normal
  of the segment, whose direction jumps at a corner.
- **Energy:** for a rigid curve without damping and friction it is conserved up to the integration error.
- **Jacobian:** analytic; on the frozen regions of section 3.4 the interval ends do not move within an iteration.

**The point model** is the discrete stiffness of the classical penalty contact.

- **Regions:** a contact region is a connected part of the curve inside the circle; intervals of neighbouring segments
  that meet at a joint form one region, so a circle across a joint gets one force, not two.
- **The force:** each region gives one force, at its deepest point, with $\delta_{\max}$ from the stationary points of the
  distance (a polynomial of degree 1, 5 or 9 per segment).
- **Conformal contact:** a seat touched over a long arc counts as one point with the depth of the deepest point. That is
  the rough approximation of the conformal contact, chosen knowingly.
- **Smoothness:** the force also rises from zero. Its point may jump where two depths inside one region become equal (a
  wavy curve), which the integral model does not have.

**Damping** ($d$, `contactDamping`, per length or per point) acts only while it does not pull.

**Friction:** the regularized Coulomb law with `dynamicFriction` and `frictionProportionalZone`, along the tangent of the
curve.

- It acts at the integration points (integral model) or at the deepest point (point model).
- The relative velocity there includes the rotation of the circle's body.
- The friction force acts at the circle's surface point $\mathbf{c} - R\,\mathbf{e}$, so it has a torque on the circle's
  body.

**Recommendation:**

- the integral model as the default - it is right for the seat of a chain roller, for cam followers in conformal grooves
  and for flat contacts, and it is smooth everywhere;
- the point model where a discrete stiffness is wanted, for a comparison with other point contacts, or for a calibrated
  point stiffness from measurements;
- a Hertzian exponent ($\delta^{3/2}$) for the point model only if asked for later.

### 3.4 The contact state in data coordinates

Maintainer 2026-11-21: without the data coordinate, Newton has severe problems: during the iterations it moves the
two bodies relative to each other; without contact the resistance is very low, with contact extremely stiff - so it
does not work even for smaller time steps.

**Why a state is needed.** A force that rises continuously from zero (section 3.3) is not enough.

- In an iteration without contact the Jacobian has no contact stiffness, so the next iterate may move the circle deep
  into the curve; in the next iteration the full stiffness pushes it far out again. Newton alternates between the two
  states instead of converging.
- Both models of section 3.3 have this: their stiffness is zero outside and large inside, whatever the smoothness at
  the transition.
- The remedy of the other contact items (`ObjectContactCircleCable2D`, `ObjectContactFrictionCircleCable2D`,
  GeneralContact) is kept: the **active set is frozen** during the Newton iteration of a step, and updated in
  `PostNewtonStep`, which repeats the step while it changes (the discontinuous iteration).

**What the state is.** The data coordinates hold, per circle, up to $n_R$ contact regions, each as the interval
$[u_a, u_b]$ of the curve parameter $u = j + x/c_j$ (segment $j$, local coordinate $x$), so that a region may extend over
several segments. $j$ is the place of the segment in the chain: the order of `segmentsData`, or the reverse order where
the segments are listed against their direction (the end of each the start of the one before, as in the chain and cam
examples); a closed curve continues a region over its last joint, $u_b > n_s$.

- $2\,n_R$ data coordinates per circle; $u_a < 0$ marks an unused region.
- $n_R$ = `maximumContactRegions`, default 2: a roller in the seat of a tooth gap has one region, a roller touching both
  flanks two. If more regions occur, the deepest $n_R$ are kept, with one warning.
- The size of the state is then fixed by the number of circles, not of the segments; two rollers on one long segment of
  a guide rail are possible, which one circle per segment (today's layout) excludes.

**During the Newton iteration**, the forces are computed on the frozen regions only.

- Integral model: $\delta(s)$ is integrated over the frozen interval with its sign, so a circle that leaves the curve
  during an iteration gets a pulling force with the same stiffness. Newton thus sees one smooth function per step,
  with a fixed domain of integration - no root finding inside the iteration, and the analytic Jacobian has no terms of
  moving interval ends.
- Point model: the deepest point within each frozen region, with its signed $\delta_{\max}$ (pulling as well).
- A circle without a region gets no force, even if it penetrates in an iteration.
- Damping and friction act on the same frozen regions.

**In `PostNewtonStep`**, steps 1 and 2 of section 3.2 find the regions of the current positions.

- The error of the discontinuous iteration is the change of the contact forces that the new regions make: the sum
  over the circles of $|\fv_i^{\mathrm{new}} - \fv_i^{\mathrm{kept}}|$, both at the current positions. It is small
  where only the ends of a region move (the integrand vanishes there) and the whole force where a region appears or
  vanishes. Below `discontinuous.iterationTolerance` the step is accepted. (Implemented this way in RG9.15.3, instead of
  the integrals over the gained or lost parts: the same in effect and one function for both models.)
- So, at convergence, a pulling force remains only within that tolerance.
- The flag `UpdateJacobian` is read by no solver (#3574); the Jacobian is recomputed by the solver's own rules.
- The explicit solvers do no post Newton step (`doPostNewtonIteration` is false), so the regions are never found
  there; the item works with the implicit and the static solvers, as the other contact items with data coordinates.

**The node.** `nodeNumber` stays required, a `NodeGenericData` of $2\,n_R\,n_c$ coordinates (initial values $-1$: no
contact; the first `PostNewtonStep` or the initial state finds the regions).

- The size changes from 3 per segment to $2\,n_R$ per circle. `CheckPreAssembleConsistency` names the required number,
  and the examples and test models are updated.
- Whether a node of the old size (3 per segment) should still be accepted, with a deprecation warning, is a question
  of section 6.

### 3.5 The interface of the revised item

| | now | revised |
|---|---|---|
| segments | `segmentsData`, `polynomialData` (refused) | `segmentsData` and `polynomialData` with 0, 2 or 4 columns (straight, cubic, quintic) |
| contact model | `contactModel` 0 (default; penetration times segment length), 1 (an integral along the segment normal) | 1 integral (default), 2 point (section 3.3); 0 deprecated, treated as 1 with a warning, since the integral model is closest to it with the same unit of `contactStiffness` (N/m$^2$) |
| state | a data node of 3 values per segment (circle, gap, velocity), frozen in Newton | a data node of $2\,n_R$ values per circle (the contact regions), frozen in Newton (section 3.4); `nodeNumber` required |
| new parameters | | `numberOfIntegrationPoints`, `maximumContactRegions` |
| outputs | gap, gap velocity and force per segment | per circle: `ForceLocal` $[f_{x,0}, f_{y,0}, f_{x,1}, \ldots]$ on circle $i$ in the frame of marker 0, `DisplacementLocal` its smallest gap (also without contact), `VelocityLocal` its rate; for the curve body: `Force` and `Torque`, the sum of the contact forces on it and their torque about the origin of marker 0, in global coordinates - the load on a sprocket |
| Jacobian | numerical over all circle bodies | analytic, local |

Results of existing models change, so the test models and examples of the item get new references - a CHANGE of the
item's behaviour, said in `revisions.md`.

## 4. Roller chain drives

Maintainer 2026-11-21: a class `RollerChainDrive`, yes; a chain wheel must also be possible on its own, by a second class
or a function, and the drive initialized accordingly; the slack span on an arc; #2106 closed.

Sources:

- ISO 606:1994, *Short-pitch transmission precision roller chains and chain wheels*, Table 1 (the chain dimensions);
- B. Schlecht, *Maschinenelemente 2*, Pearson, chapter 22, Fig. 22.35 and Tab. 22.29: the tooth form of the chain wheels
  after DIN 8196.

### 4.1 The parts and their classes

| class (exudyn.machines) | what it is | made from |
|---|---|---|
| `RollerChain` | the chain: pitch, roller, pin, plate, widths | its dimensions, or `RollerChain.FromStandard('08B')` |
| `RollerChainSprocket` | one chain wheel: radii, angles, outline, contact segments | a `RollerChain` (or pitch and roller diameter) and the number of teeth |
| `RollerChainDrive` | sprockets placed in a plane and the chain around them: the poses of the links, the phases of the sprockets, the slack | the `RollerChain` and a list of (sprocket or number of teeth, centre, side) |

So a chain wheel is built on its own - `RollerChainSprocket(RollerChain('08B'), nTeeth=17)` - and drawn with
`graphics.RollerChainSprocket`, without a drive; a `RollerChainDrive` takes the sprocket objects, or numbers of teeth
from which it builds them. The same pattern as `InvoluteGear` with `graphics.InvoluteGear`: geometry in `machines`,
drawing in `graphics`.

**`RollerChain(pitch, rollerDiameter, innerWidth, pinDiameter, plateDepth, toothWidth=None, plateThickness=None)`**:

- **Dimensions** (maintainer 2026-11-21): a simple roller chain, given by its dimensions. The roller diameter matters
  most (the contact); the others are for the drawing, except the pin. `toothWidth` and `plateThickness` get defaults
  when not given: $B_1 \approx 0.93\, b_1$ (the ratio of the table below), and $0.12\,p$, as neither standard table gives the plate thickness.
- **From a chain number:** `RollerChain.FromStandard(chainNumber)` takes the dimensions from a dict of dicts,
  `rollerChainDimensions` in `exudyn.machines`, so it is easily extended and read; no strengths, measuring forces or
  multiplex widths. The values are those of ISO 606:1994 Table 1 (series B = DIN 8187) and the tooth width and relief
  of DIN 8196 (Schlecht, Tab. 22.29), in mm:

| chain | `pitch` $p$ | `rollerDiameter` $d_1$ | `innerWidth` $b_1$ | `pinDiameter` $d_2$ | `plateDepth` $h_2$ | `toothWidth` $B_1$ | `reliefF` $F$ |
|---|---|---|---|---|---|---|---|
| 05B | 8.0 | 5.00 | 3.00 | 2.31 | 7.11 | 2.8 | 5 |
| 06B | 9.525 | 6.35 | 5.72 | 3.28 | 8.26 | 5.3 | 6 |
| 08B | 12.7 | 8.51 | 7.75 | 4.45 | 11.81 | 7.2 | 8 |
| 10B | 15.875 | 10.16 | 9.65 | 5.08 | 14.73 | 9.1 | 10 |
| 12B | 19.05 | 12.07 | 11.68 | 5.72 | 16.13 | 11.1 | 11 |
| 16B | 25.4 | 15.88 | 17.02 | 8.28 | 21.08 | 16.2 | 15 |
| 20B | 31.75 | 19.05 | 19.56 | 10.19 | 26.42 | 18.5 | 18 |
| 32B | 50.8 | 29.21 | 30.99 | 17.81 | 42.29 | 29.4 | 29 |

The roller diameter and the pin diameter are maxima, the inner width a minimum, the plate depth the maximum of the inner
plate; for a model they are the nominal values. The library stores lengths in metres (the table divided by 1000), like
the other machine elements. Further chain numbers are added to the dict by the user or later.

### 4.2 The sprocket: `machines.RollerChainSprocket`

The tooth form after DIN 8196, from Schlecht, Fig. 22.35 ($d_1$ the roller diameter, $z$ the number of teeth, mm):

| quantity | formula | Schlecht, eq. |
|---|---|---|
| pitch diameter | $d = p / \sin(180^\circ / z)$ | (22.85) |
| root diameter | $d_f = d - d_1$ | (22.86) |
| tip diameter | $d + p(1 - 1.6/z) - d_1 \le d_a \le d + 1.25 p - d_1$ | (22.87), (22.88) |
| diameter of the relief below the chain | $d_s = d - 2F$, $F$ from Tab. 22.29 | (22.89) |
| roller seating radius | $0.505\, d_1 \le r_1 \le 0.505\, d_1 + 0.069\, d_1^{1/3}$ | (22.90), (22.91) |
| tooth flank radius | $0.12\, d_1 (z + 2) \le r_2 \le 0.008\, d_1 (z^2 + 180)$ | (22.92), (22.93) |
| roller seating angle | $120^\circ - 90^\circ/z \le \chi \le 140^\circ - 90^\circ/z$ | (22.94), (22.95) |
| chamfer of the tooth (axial) | $c = 0.1 \ldots 0.15\, p$, chamfer radius $r_3 \ge p$ | (22.96), (22.97) |
| tooth width $B_1$ (simple, multiplex), $B_2$, $B_3$, $e$, $r_4$ | by chain number | Tab. 22.29 |

The formulas agree with the secondary sources of the first version of this note; the tooth width and the chamfer are
added. Example, chain 08B ($p = 12.7$, $d_1 = 8.51$), $z = 17$: $d = 69.12$, $d_f = 60.61$, $72.11 \le d_a \le 76.48$,
$4.30 \le r_1 \le 4.44$, $19.4 \le r_2 \le 31.9$, $114.7^\circ \le \chi \le 134.7^\circ$.

**The profile of a tooth gap**:

- the seating arc of radius $r_1$, its centre at the pitch point (the roller centre on the pitch circle), over the angle
  $\chi$, symmetric to the radial line;
- at both of its ends a flank arc of radius $r_2$, tangent to it and curved the other way (convex, its centre on the side
  of the tooth), up to the tip circle $d_a$;
- the tip: a short arc of the tip circle between the flanks of a tooth.

The limits leave room for the manufacturing tolerances; neither source pairs them into profiles. The constructor takes
`profile = 'mean'` (the mean of each pair, the default, maintainer 2026-11-21), `'minimumGap'` ($r_1$ min, $r_2$ max,
$\chi$ max - the tightest seat) or `'maximumGap'` ($r_1$ max, $r_2$ min, $\chi$ min), or the values themselves; the
profiles are checked by drawing them against Fig. 22.35.

**Methods**:

- `GenerateProfile(pointsPerArc)`: the closed outline as points, for the drawing;
- `GenerateSegments(polynomial=True)`: `segmentsData` and `polynomialData` for `ObjectContactCurveCircles` (contact
  side right), the seating arc and each flank as one or two polynomial segments (section 3); with `polynomial=False`
  straight segments only, for the item as it is today;
- the radii, angles and diameters as attributes.

**Graphics**:

- `graphics.RollerChainSprocket(sprocket, width, centerPoint, rotationMatrix, boreRadius, chamfer=True, color, ...)` by
  `SolidExtrusion` like `graphics.InvoluteGear`, the width $B_1$ by default, the axial chamfer optional;
- `graphics.RollerChainLink(chain, inner=True, ...)`: the plates, pins and rollers of an inner or an outer link from the
  `RollerChain`, moved from `chainDriveExample.py` (`GraphicsChainPlate`, `GraphicsChainLink`) into the library.

### 4.3 Initializing a chain drive: `machines.RollerChainDrive`

A belt of ANCF elements is built along the reeving curve and pretensioned by its reference strain. A chain of rigid
links has an integer number of links of the pitch length, and its pins must sit in the seats of the teeth: the length
of a taut path is not a multiple of the pitch, and the sprockets have phases.

The algorithm (the sprockets in order around the chain, each with its side as in `CreateReevingCurve`):

1. The pitch circles and their common tangents give the taut length $L$ (the reeving curve on the pitch circles), and
   the number of links $n = \lceil L / p \rceil$, rounded up to an even number unless given (an odd number needs a
   cranked link).
2. On the first sprocket the pins sit in the seats of its phase (given, default 0). A **tight span** from the last
   seated pin of a sprocket to the first of the next is a straight run of $m$ links: the phase of the next sprocket is
   the root of a 1D equation that puts a seat at the distance $m\,p$ from the departing pin - the polygon effect
   included, the pins exactly on the pitch polygons.
3. The **slack span** (by default the last one, back to the first sprocket) takes the remaining links: $N$ links
   between two fixed pins at a distance $d < N p$, on a circular arc of equal chords $p$ - the radius $R$ the root of
   $2 R \sin(N \arcsin(p / (2R))) = d$ -, bulging to the side given (outwards or downwards); checked against the
   sprockets.
4. Alternatively, for two sprockets: the centre distance adjusted to the integer chain length (the inverse of the
   chain length formula), all spans taut; or the position of a tensioner given by the remaining length.

The constraints of the joints are then satisfied exactly at the start, the rollers in their seats; the drive starts
from rest with a ramp of the driving speed (the example's driven sprocket), so that no consistent initial velocities
are needed.

`machines.RollerChainDrive(chain, sprockets, nLinks=None, slackSpan=-1, slackSide=..., ...)`:

- `sprockets`: a list of `[sprocket or nTeeth, center, side]`;
- the constructor computes the poses of the links, the phases of the sprockets, the number of links and the slack;
- `CreateItems(mbs, sprocketMarkers, linkMass, linkInertia, contactStiffness, contactDamping, friction, graphics...)`
  creates the links (rigid bodies in 2D), the revolute joints, one `ObjectContactCurveCircles` per sprocket with the
  rollers as circles, and returns the item numbers;
- the phases are needed for the sprocket bodies before `CreateItems`, and the poses for sensors and drawings after it,
  which is why it is a class.

Implemented in RG9.16.3 (#3631) with these differences: the sprocket after the slack span gets the phase given
(`phase`), the others follow; a tight span ends at the first point of the next pitch circle at a whole number of links
from the departing pin, at or after the tangent point, and this point is a seat - so the polygon effect is in the
initial poses; the alternative 4 is `RollerChainDrive.CenterDistance` (the taut length on the pitch circles equal to
the chain length), a tensioner is a sprocket of the path on a body of its own (as in the example). The axial chamfer of
the drawing is not done.

### 4.4 The chain example and the test

- `chainDriveExample.py` rebuilt on these functions: two or three sprockets, a tensioner, the ISO profile, drawn.
- A test model of the **polygon effect**: a driver at constant speed $\omega$, a short tight span: the speed of the
  span varies between $\omega r_p \cos(\pi/z)$ and $\omega r_p$ with the tooth frequency $z \omega / 2\pi$ - analytic, checked
  with stiff contacts; the mean transmission ratio $z_2 / z_1$.

Implemented in RG9.16.5 (#3636) as a winch, `rollerChainPolygonEffectTest.py`: the sprocket pays out a strand to a
slider pulled by a force, against the exact speed of the slider from the angle of the sprocket. In a closed drive of
rigid links both sprockets fix the tight span, so the contacts alone take up the speed variation and the span rattles
(about 10 % of scatter, more than the effect); the free end of the strand removes this. The mean transmission ratio
is checked in `rollerChainDriveTest.py`.

## 5. Representative tests of the item

| test | checks |
|---|---|
| circles on offset markers of a rotating body | the Jacobian bug of section 2.1 |
| the item's Jacobian against central differences (test_systemJacobians.py) | the analytic Jacobian, once written |
| a circle rolling without friction through a C1 polynomial bowl, and over a corner of straight segments | energy conserved up to the integration error; no force jump at the joints and corners |
| a roller pressed into a seat of radius $1.01\,R$ (conformal), and between two flanks | the force against a fine integration (integral model) and against $k\,\delta_{\max}$ (point model); the two contact regions |
| a circle at rest on a cubic bump | the static gap at the analytic closest point |
| a cam follower with a known cam (a circular eccentric) | the follower lift against the analytic lift |
| the polygon effect of section 4.4 | the chain on the item |

## 6. Sub-steps

RG9.15 (`ObjectContactCurveCircles` finalized):

| step | content |
|---|---|
| RG9.15.1 | this evaluation |
| RG9.15.2 | the fixes: the Jacobian of the circle markers (also on bodies of different kinds), the contact side in the description; tests of offset circle markers |
| RG9.15.3 | the polynomial segments and the contact models of sections 3.2 and 3.3 for all segments (the integral model from a potential and the point model, the interval ends by polynomial roots, Gauss points, friction with the torque on the circle body), the contact regions per circle in the data coordinates with the discontinuous iteration (section 3.4), the outputs per circle and on the curve body, the pre-assemble check; the tests of section 5 |
| RG9.15.4 | the analytic local Jacobian and the filter by bounding circles, measured on the chain; the remark "requires further testing" removed when the tests pass |

RG9.16 (roller chain drives):

| step | content |
|---|---|
| RG9.16.1 | this recommendation |
| RG9.16.2 | `machines.RollerChain`, `machines.RollerChainSprocket` (the tooth form after DIN 8196), `graphics.RollerChainSprocket`, `graphics.RollerChainLink` |
| RG9.16.3 | `machines.RollerChainDrive`: the poses, the phases, the slack span, the alternatives; `CreateItems` |
| RG9.16.4 | `chainDriveExample.py` rebuilt; the test model of the polygon effect |

Decided (maintainer 2026-11-21): the class `RollerChainDrive`, a sprocket class of its own, `RollerChain` from its
dimensions with `FromStandard` and a dict of a few chain numbers; the slack span on an arc; the profile `mean` by default.

Decided (maintainer 2026-11-21): the outputs per circle, and the force and torque on the curve body.

Decided (maintainer 2026-11-21): the two contact models of section 3.3, integral (default) and point; `contactModel` 0
deprecated and treated as the integral model. The data node stays (section 3.4): without it Newton fails.

Questions to the maintainer:

1. The state of section 3.4 - up to `maximumContactRegions` = 2 regions per circle as intervals of the curve parameter,
   the forces on the frozen regions with pulling allowed during the iteration?
2. A data node of the old size (3 per segment): refused with a message naming the new size (recommended - the item
   was little used and marked "requires further testing"), or accepted with a deprecation warning?
