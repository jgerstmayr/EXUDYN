# ObjectContactCurveCircles and roller chain drives

ObjectContactCurveCircles inside: the segments, the contact regions as the state of the discontinuous iteration, the
integral and the point model, the analytic Jacobian and the bounding circles; and the roller chains of
`exudyn.machines` built on it, with the initialization of a chain drive. What a user sets is on the item page
[ObjectContactCurveCircles](../../generated/items/ObjectContactCurveCircles.md) (the equations of the two models, the
friction, the state, the outputs) and on the pages of [exudyn.machines](../../generated/pythonUtilities/machines.md) and
[exudyn.graphics](../../generated/pythonUtilities/graphics.md); this page says how it is computed.

## 1. The files

- `definitions/itemDefsObjects.py`: the item: parameters, outputs, the description with the equations
- `src/ImplObjects/CObjectContactCurveCircles.cpp`: the geometry, the regions, the forces, the Jacobian, the post Newton step, the drawing
- `src/System/checkPreAssembleConsistenciesObjects.cpp`: `MainObjectContactCurveCircles::CheckPreAssembleConsistency`
- `python/exudyn/machines.py`: `rollerChainDimensions`, `RollerChain`, `RollerChainSprocket`, `RollerChainDrive`
- `python/exudyn/graphics.py`: `RollerChainSprocket`, `RollerChainLink`

## 2. The curve

The curve lies in the $x$-$y$ plane of the frame of marker 0, a rigid marker; all quantities of the item are planar, in
that frame. A row of `segmentsData` is the chord of a segment from $\mathbf{p}_0$ to $\mathbf{p}_1$, of length $c$, with
the unit tangent $\mathbf{t}$ and the normal $\mathbf{n} = [t_y, -t_x]^T$ to the exterior, on the right of
$\mathbf{p}_0 \to \mathbf{p}_1$. A point of the segment is

$$
\mathbf{r}(\xi) = \mathbf{p}_0 + c\,\xi\,\mathbf{t} + w(\xi)\,\mathbf{n}, \qquad \xi \in [0, 1],
$$

with the normal deflection $w(\xi) = \sum_{k=1}^{d} w_k \xi^k$ from the row of `polynomialData` (`MakeSegment`):

| columns of `polynomialData` | degree $d$ | the deflection |
|---|---|---|
| 0 | 0 | straight |
| 2: $[\alpha_0, \alpha_1]$ | 3 | cubic Hermite: $w(0) = w(1) = 0$, the slopes $\alpha_0$, $\alpha_1$ along the chord at the ends |
| 4: $[\alpha_0, \alpha_1, \beta_0, \beta_1]$ | 5 | quintic Hermite: in addition the second derivatives $\beta_0$, $\beta_1$ by the chord coordinate (for small slopes the curvatures) |

A curve is C1 where the slopes of adjacent segments agree, and nearly C2 with the quintic deflection; an arc of a circle
needs 4 to 8 quintic segments where it needs 30 to 60 straight ones.

**The chain parameter.** A point has the curve parameter $u = k + \xi$, $k$ the place of its segment in the chain. The
chain is the order of `segmentsData`, or the reverse order if the segments are listed against their direction - the end
of each the start of the one before; `ReversedChain` counts which of the two joins more neighbouring rows. Two segments
are connected where the end of one is the start of the next to $10^{-12}$ of their lengths (`Connected`); a curve whose
last segment is connected to its first is closed.

**The bounding circles.** Each segment has a bounding circle about the middle of its chord, of radius
$c/2 + \sum_k |w_k|$; the curve has one about the box of the segment circles. A circle outside the bounding circle of the
curve or of a segment is skipped without a further test.

## 3. The contact regions

A point of the curve is inside circle $i$ (centre $\mathbf{p}_c$, radius $R$) where
$|\mathbf{r}(\xi) - \mathbf{p}_c| < R$. `InsideIntervals` finds the intervals of $\xi$ inside the circle on one segment:

- straight: the roots of the quadratic, clipped to $[0, 1]$;
- polynomial: the sign changes of $|\mathbf{r}(\xi) - \mathbf{p}_c|^2 - R^2$ at 16 samples, each refined by bisection;
  at most 8 intervals per segment.

`ComputeContactRegions` walks the segments in the chain order and joins an interval that starts at $\xi = 0$ with the one
of the previous connected segment that ends at $\xi = 1$, and the region at the end of a closed curve with the one at its
start ($u_b > n_s$ then). A **contact region** is such a joined interval $[u_a, u_b]$; it may run over several segments, so
a circle across a joint has one region, not two.

**The state.** The `NodeGenericData` holds $2\,n_R$ coordinates per circle, $n_R$ = `maximumContactRegions` (default 2:
a roller in the seat of a tooth gap has one region, a roller touching both flanks two), $u_a = -1$ for an unused region.
If a circle has more regions, the $n_R$ whose middle point is closest to the centre are kept, with the item warning
`tooManyContactRegions` of `exudyn.diagnostics` (category `itemWarnings`, printed once). The size of the state depends on the circles, not on
the segments, so two rollers on one long segment are two regions of two circles.

**The discontinuous iteration.** The regions are kept during the Newton iteration of a step and are replaced in
`PostNewtonStep`:

- during the iteration the forces are computed on the kept regions only, with the penetration $\delta$ of either sign:
  a circle that leaves the curve within an iteration is pulled back with the same stiffness, a circle without a region
  gets no force even if it penetrates. Newton thus sees one smooth function per step on a fixed domain of integration -
  no search inside the iteration, and no terms of moving interval ends in the Jacobian;
- `PostNewtonStep` finds the regions of the current configuration and returns the error
  $\sum_i |\mathbf{f}_i^{\mathrm{new}} - \mathbf{f}_i^{\mathrm{kept}}|$, the change of the force on each circle that the new
  regions make, both at the current positions. It is small where only the ends of a region move (the integrand vanishes
  there) and the whole force where a region appears or vanishes; the step is repeated while it is above
  `discontinuous.iterationTolerance`, so a pulling force remains at convergence only within that tolerance;
- `PostNewtonFlags::UpdateJacobian` is set where a region appears or vanishes; the modified Newton method updates its
  Jacobian then if `discontinuous.updateJacobianAfterSwitch` is set;
- the explicit solvers do no post Newton step, so the regions are never found there: the item works with the implicit
  and the static solvers, as the other contact items with data coordinates.

Without the kept state Newton alternates between the soft state without contact, in which an iterate moves the circle
deep into the curve, and the stiff state with contact, which pushes it far out again - whatever the smoothness of the
force at the transition.

## 4. The forces

The force of one point of the curve on circle $i$ is computed by `ContactAt`: the penetration and its direction

$$
\delta = R - |\mathbf{p}_c - \mathbf{r}|, \qquad \mathbf{e} = \frac{\mathbf{p}_c - \mathbf{r}}{|\mathbf{p}_c - \mathbf{r}|}
$$

(the segment normal where the centre lies on the curve), the relative velocity
$\mathbf{v}_{rel} = \mathbf{v}_c - (\mathbf{v}_0 + \boldsymbol{\omega}_0 \times \mathbf{r})$ against the curve point moving
with marker 0, $\dot\delta = -\mathbf{e}^T\mathbf{v}_{rel}$, and the pressure $p = k\,\delta + d\,\dot\delta$ for
$\delta > 0$, at least 0 (the damping does not pull), $p = k\,\delta$ for $\delta \le 0$ within a kept region.

| `contactModel` | the force on circle $i$ | `contactStiffness` |
|---|---|---|
| 1, integral (default) | $\mathbf{f}_i = \int p\,\mathbf{e}\,\mathrm{d}s$ over each region, by `numberOfIntegrationPoints` (1 to 5, default 4) Gauss points per region and segment, the weight with $|\mathbf{r}'(\xi)|$ for the arc length | per length of curve, N/m$^2$ |
| 2, point | $p\,\mathbf{e}$ at the deepest point of each region | of the point, N/m |
| 0 | deprecated, computed as 1, with a warning | |

**The integral model** is the force of a Winkler bedding along the curve, of the potential
$E = \frac{k}{2}\int \delta^2\,\mathrm{d}s$. A roller of radius $R$ pressed into a seat of radius $1.01\,R$ touches it over
a long arc with small penetrations, and the stiffness grows with the length in contact, as in the real seat. $\delta$
vanishes at the ends of a region, so the force rises from zero when contact starts and is continuous along the curve,
across joints and across the corners of straight segments; for a rigid curve without damping and friction the energy is
conserved up to the integration error. Every region of every circle counts, so multiple contacts need nothing special: a
roller touching both flanks of a tooth gap, two rollers on one segment, a circle across a joint, where each segment
integrates its own part.

**The point model** is the discrete stiffness of the classical penalty contact. The deepest point of a region is the
closest point of each of its pieces (`ClosestPoint`: 8 samples, a golden section between the neighbouring samples and up
to 3 Newton steps on $(\mathbf{p}_c - \mathbf{r})\cdot\mathbf{r}' = 0$, since the distance is flat at its minimum and the
golden section finds it only to about $10^{-8}$), the closest of these over the pieces. A conformal seat counts as one
point with the depth of the deepest point - the rough approximation of a conformal contact, chosen knowingly; the point
may jump where two depths inside one region become equal (a wavy curve).

**Friction** (`dynamicFriction` $\mu$, `frictionProportionalZone` $v_{reg}$) acts at the same points - the Gauss points or
the deepest point - along $\mathbf{t}_c = [-e_y, e_x]^T$, against the tangential velocity
$v_t = \mathbf{t}_c^T\mathbf{v}_{rel} - \omega R$ of the surface point $\mathbf{p}_c - R\,\mathbf{e}$ of the circle, which
includes the rotation $\omega$ of the circle body: $f_t = -\mu\,|p|\,v_t/v_{reg}$ for $|v_t| < v_{reg}$, else
$-\mu\,|p|\,\mathrm{sign}(v_t)$. It has a torque $-R f_t$ on the circle body; there is no sticking state.

**The sums** (`ComputeConnectorProperties`): the force and the friction torque of each circle, in the frame of marker 0;
on the curve body their negative sum and the torque of the forces about the origin of marker 0. `ComputeODE2LHS` applies
the force of circle $i$ through the position Jacobian of its own marker $1 + i$ and the torque through its rotation
Jacobian, so the circle markers may sit off the reference point of their bodies and on bodies of different kinds; all
markers must be rigid (position and orientation).

**The outputs** per circle: `ForceLocal` (on the kept regions), `DisplacementLocal` the smallest gap to the curve and
`VelocityLocal` its rate (`ComputeGaps`, from the current configuration over all segments, also without contact); on the
curve body `Force` and `Torque` in global coordinates - the load on a sprocket or a cam.

## 5. The Jacobian

`ComputeLocalJacobianODE2` returns the Jacobian as sparse triplets, $f_{ODE2}\,\partial\mathbf{L}/\partial\mathbf{q} +
f_{ODE2,t}\,\partial\mathbf{L}/\partial\dot{\mathbf{q}}$:

- the forces of a circle on its kept regions are a function of 8 local inputs (`ContactInput`): the position and the
  velocity of its centre, the angular velocity of its body, the velocity and the angular velocity of marker 0, all in
  the frame of marker 0. `ContactAt` and `CircleContact` are templated and evaluated with `AutoDiff<8>` (`DReal8`);
- the chain rule through the markers: their position and rotation Jacobians, the turning of the frame of marker 0
  (the cross products with its rotation Jacobian), $\partial\mathbf{v}/\partial\mathbf{q}$ and
  $\partial\boldsymbol{\omega}/\partial\mathbf{q}$ (`GetVelocity_q`, only with damping or friction), and the derivatives of
  the marker Jacobians at the force of each marker (`ComputeMarkerDataJacobianDerivative`);
- in the point model the deepest point moves along the curve with the centre,
  $\partial\mathbf{r}/\partial\mathbf{p}_c = \mathbf{t}\mathbf{t}^T/(1 - d\,\kappa)$, $d$ the distance and $\kappa$ the
  curvature towards the centre, with $1 - d\kappa$ bounded below by 0.05 for a conformal seat; at the end of a piece (a
  corner) the point stays;
- only the circles with a kept region contribute; where a marker lacks the derivative of its Jacobian or of its
  velocity, the function returns false and the system differentiates the item numerically.

The segments of the chain, the regions and the kept forces of the post Newton step are `thread_local`, the Jacobian works
in `temp.markerTemp` and `temp.jacobianTemp`, so a step allocates nothing.

**Measured** on a chain drive of rigid links, 1 s of 10000 steps: a Jacobian 2.1 ms numerically, 29 $\mu$s analytically;
the run 4.62 s to 2.71 s with modified Newton (5.6 iterations per step either way), full Newton 16 times faster; the post
Newton step 0.80 s to 0.18 s by the bounding circles and the segments made once per call. With the numerical Jacobian
Newton stalled near a residual of $10^{-9}$ at rest; the analytic one converges at the default tolerance.

## 6. Roller chains: `exudyn.machines`

The geometry is in `machines`, the drawing in `graphics`, as for `InvoluteGear`. Sources: ISO 606:1994, Table 1 (the chain
dimensions); B. Schlecht, *Maschinenelemente 2*, Pearson, chapter 22, Fig. 22.35 and Tab. 22.29 (the tooth form of the
chain wheels after DIN 8196).

**`RollerChain`** stores the dimensions in metres: `pitch` $p$, `rollerDiameter` $d_1$ (the contact), `innerWidth` $b_1$,
`pinDiameter` $d_2$, `plateDepth` $h_2$, `toothWidth` $B_1$, `plateThickness`, `reliefF` $F$; a dimension not given gets
its ratio to the pitch of chain 08B ($B_1 = 0.93\,b_1$, the plate thickness $0.12\,p$, which neither standard gives).
`RollerChain.FromStandard('08B')` takes them from the dict `rollerChainDimensions` (mm): series B, 05B to 32B, of ISO 606
Table 1 (the roller and pin diameter and the plate depth maxima, the inner width a minimum, used as nominal values) with
$B_1$ and $F$ of DIN 8196; no strengths, measuring forces or multiplex widths. Further chain numbers are entries of the
dict.

**`RollerChainSprocket(chain, nTeeth, profile='mean', ...)`** computes the dimensions of DIN 8196 (mm in the formulas):

| quantity | formula | Schlecht, eq. |
|---|---|---|
| pitch diameter | $d = p/\sin(180^\circ/z)$ | (22.85) |
| root diameter | $d_f = d - d_1$ | (22.86) |
| tip diameter | $d + p(1 - 1.6/z) - d_1 \le d_a \le d + 1.25\,p - d_1$ | (22.87), (22.88) |
| relief diameter | $d_s = d - 2F$ | (22.89) |
| seating radius | $0.505\,d_1 \le r_1 \le 0.505\,d_1 + 0.069\,d_1^{1/3}$ | (22.90), (22.91) |
| flank radius | $0.12\,d_1(z + 2) \le r_2 \le 0.008\,d_1(z^2 + 180)$ | (22.92), (22.93) |
| seating angle | $120^\circ - 90^\circ/z \le \chi \le 140^\circ - 90^\circ/z$ | (22.94), (22.95) |

The term $0.069\,d_1^{1/3}$ is not homogeneous and is evaluated in mm. The limits leave room for the tolerances; `profile`
takes the mean of each pair, `'minimumGap'` ($r_1$ min, $r_2$ max, $\chi$ max: the tightest seat) or `'maximumGap'`, and
each value may be given instead; the tip diameter is the mean of its limits by default. Chain 08B with $z = 17$:
$d = 69.12$, $d_f = 60.61$, $72.11 \le d_a \le 76.48$, $4.30 \le r_1 \le 4.44$, $19.4 \le r_2 \le 31.9$,
$114.7^\circ \le \chi \le 134.7^\circ$.

The profile of a tooth gap (`_ComputeGap`, `_GapArcs`): the seating arc of radius $r_1$ about the pitch point over the
angle $\chi$, symmetric to the radial line; at both of its ends a convex flank arc of radius $r_2$ tangent to it, up to
the tip circle or to the middle of the tooth, whichever comes first (found by bisection); the tip arc between the flanks.
Gap 0 is centred on the local $x$-axis, the seats at the angles $2\pi j/z$ on the pitch circle (`SeatAngles`).

- `GenerateProfile(pointsPerArc)`: the closed outline, counterclockwise, for the drawing;
- `GenerateSegments(polynomial=True, maxSegmentAngle)`: the outline for ObjectContactCurveCircles, counterclockwise, so
  that the exterior is on the right; each arc in quintic segments of at most 30 degrees with the exact end slopes
  $\pm\tan h$ and second derivatives $\mp 1/(r\cos^3 h)$ ($h$ half the angle of the segment), or with `polynomial=False`
  in straight segments of at most 5 degrees.

**`graphics.RollerChainSprocket`** extrudes the outline (`SolidExtrusion`), the width $B_1$ by default, with an optional
bore; **`graphics.RollerChainLink`** draws an inner link (inner plates and rollers) or an outer link (outer plates and
pins), the first pin at the origin, the second at $[p, 0, 0]$.

## 7. Initializing a chain drive: `RollerChainDrive`

A belt of ANCF elements is pretensioned by its reference strain; a chain of rigid links has a whole number of links of
the pitch length and its pins must sit in the seats, while the length of a taut path is no multiple of the pitch and the
sprockets have phases. `RollerChainDrive(chain, sprockets, nLinks=None, slackSpan=-1, slackSide=None, phase=0.)` takes
the sprockets as `[sprocket or nTeeth, center, side]` in the order around the chain, the side `'L'`/`'R'` as in
`beams.CreateReevingCurve`, and computes the poses so that the joints are closed and the rollers seated:

1. The common tangents of the pitch circles (`_Tangent`) and the wraps give the taut length.
2. The walk starts on the sprocket after the slack span, turned by `phase`: the pins in its seats from the first seat at
   or after the arrival up to the departure (a seat beyond the departure, as at a tensioner of small wrap, is the only
   one). A **tight span** of $m$ whole links runs from the departing pin to the first point of the next pitch circle at
   the distance $m p$ at or after the tangent point (`_CirclePoint`); that point is a seat and gives the phase of the
   next sprocket. The pins lie exactly on the pitch polygons, so the polygon effect is in the initial poses.
3. The **slack span** (`slackSpan`, by default from the last sprocket to the first) takes the remaining $N$ links between
   two fixed pins at the distance $d < N p$, on a circular arc of equal chords: the turning $\gamma$ between the links
   from $p\sin(N\gamma/2)/\sin(\gamma/2) = d$ by bisection (`_SlackAngle`), bulging towards `slackSide` (default away from
   the centres of the sprockets).
4. `nLinks` by default the taut length over the pitch, rounded up to an even number (an odd number needs a cranked
   link), and longer by two while the slack span would not exceed its chord. A pin deeper inside a pitch circle than
   the roller radius gives a warning: the slack span runs into a sprocket, e.g. with `slackSide` downwards for an upper slack span.

The results: `pinPositions` (the first pin of each link), `linkAngles`, `phases` (per sprocket, modulo one tooth),
`nLinks`, `tautLength`, `slackLinks`, `slackChord`. `RollerChainDrive.CenterDistance(chain, nTeeth0, nTeeth1, nLinks)` is
the inverse of the chain length for two sprockets passed on the same side: the distance at which the taut length equals
$n p$ (bisection); a drive at that distance has a slack span of nearly no sag (17 and 25 teeth, 80 links: 0.37379 m). A
tensioner is a sprocket of the path on a body of its own, as in `chainDriveExample.py`.

`CreateItems(mbs, sprocketMarkers, contactStiffness, ...)` creates the links as `ObjectRigidBody2D` with the reference
point at the first pin and the centre of mass at $p/2$ (mass and inertia of steel plates and a roller by default), the
`RevoluteJoint2D` between them, and per sprocket one ObjectContactCurveCircles with all rollers as circles on the
polynomial segments, `maximumContactRegions` 2; the sprocket bodies, at the centres and turned by `phases`, are the
caller's. It returns the lists `links`, `nodes`, `markers`, `joints`, `contacts`, `dataNodes`. The joints are closed
exactly at the start, so a drive starts from rest with a ramp of the driving speed and needs no consistent initial
velocities.

## 8. Tests and examples

- `TestModels/contact/contactCurveCirclesModelsTest.py`: the integral model on a line against $mg = k(aR - h^2\ln((R+a)/h))$, $a = \sqrt{R^2 - h^2}$; the point model $h = R - mg/k$ with `Force` and `Torque` on the curve body; a circle across a joint and across the closing joint of a closed curve; two regions in a V-groove of 30 degrees; rolling with friction at $v = 2v_0/3$; a disc in a bowl of quintic segments without friction and damping, energy conserved
- `TestModels/contact/contactCurveCirclesMarkersTest.py`: circle markers off the reference point of a bar, and on a 2D and a 3D rigid body
- `TestModels/contact/contactCurveCirclesFrictionTest.py`: a sliding circle decelerated by $\mu g$, turned by the friction torque until it rolls; the outputs per circle
- `TestModels/contact/contactCurveExample.py`: a pin in a curve of 64 points, a pin in a bucket
- `testing/test_systemJacobians.py`: models `ContactCurveCircles`, `ContactCurveCirclesPoint`: the local Jacobian against the system-wide numerical one, with offset markers, a cubic segment, damping and friction
- `TestModels/connectors/rollerChainDriveTest.py`: the DIN 8196 values of 08B, $z = 17$; a drive of three sprockets with every link one pitch long, the rollers in the seats; a drive of 12 and 18 teeth turning at the ratio $z_1/z_2$
- `TestModels/connectors/rollerChainPolygonEffectTest.py`: the polygon effect: the speed of a strand paid out by a sprocket at constant speed between $\omega r\cos(\pi/z)$ and $\omega r$, against the exact speed from the angle of the sprocket
- `MiniExamples/ObjectContactCurveCircles.py`: a circle at rest on a segment
- `Examples/chainDriveExample.py`, `camFollowerExample.py`, `contactCurveWithLongCurve.py`, `contactCurvePolynomial.py`: a chain drive with a tensioner, a cam follower, a long curve from the reeving functions, a pin on a polynomial arc

The polygon effect is tested as a winch, the strand free at its end: in a closed drive of rigid links both sprockets fix
the tight span, so the contacts alone take up the speed variation and the span rattles, by about 10 % of the speed of a
link - more than the effect of 3.4 % for $z = 12$.

## 9. Not built

- a Hertzian exponent ($\delta^{3/2}$) for the point model;
- a sticking state of the friction;
- the axial chamfer of the teeth in `graphics.RollerChainSprocket` ($c = 0.1 \ldots 0.15\,p$, $r_3 \ge p$, Schlecht
  (22.96), (22.97)).
