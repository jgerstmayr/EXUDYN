# The curve markers inside

How a curve is held in C++ (`EGeometry::Curve`), how the three curve markers put it on bodies, how their users - the
curve joints and the tube contacts - take the coordinates of a segment, switch the segment after a step and find the
closest points. What a user does is in the manual, [Curves in space](../../manual/theoryCurves.md); the Python builder
`curves.CurveBuilder` and the beam elements along a curve are in [beamCurves.md](beamCurves.md).

## 1. The files

| file | what |
|---|---|
| `src/Linalg/GeometryCurve.h` | `EGeometry::Curve`: the segments, their evaluation with the frame, the boxes, the closest point, `SwitchSegment`, `BSplineSegmentWeights` |
| `src/Pymodules/PyCurve.h` | `exudyn.cUtilities.Curve`, bound in `definitions/pybindCUtilities.py` |
| `python/exudyn/curves.py` | the segment matrix: `LineSegment`, `ArcSegment`, `HelixSegment`, `ScrewSegment`, `PolynomialSegment`, `HermiteSegment`, `TransitionSegment`, `SplineCurve`, `RotationMinimizingDirectors`, `CurveMatrix`, `CurveState`, `CurveBuilder` |
| `src/Main/MarkerData.h` | `CurveMarkerData`, what a curve marker returns |
| `src/System/CMarker.h` | the curve functions of a marker of type `Marker::Curve`: `ComputeCurveData`, `FindCurveSegment`, `SwitchCurveSegment`, `GetCurveODE2Coordinates`, `CurveCoordinatesDependOnSegment`, `GetCurveRange`, `GetCurveSegmentRange`, `GetCarrierMarkerNumber`, `ComputeCurveJacobianDerivative` |
| `src/ImplMarkers/CMarkerRigidCurve.cpp`, `CMarkerBeamCurve.cpp`, `CMarkerSuperElementCurve.cpp` | the three markers |
| `src/ImplObjects/JointCurve.h`, `CObjectJointCurve.cpp`, `CObjectJointCurve2D.cpp` | the curve joints and what they share |
| `src/ImplObjects/CurveContactFunctions.h`, `CurveContact.h` | the closest points (`CurveContact::ClosestCurvePoint`, `ClosestPointsOfCurves`, `ClosestCurvePointToCircle`) and the pair of two tubes |
| `src/ImplObjects/CObjectContactSphereCurve.cpp`, `CObjectContactCurveCurve.cpp`, `CObjectContactCircleCurve.cpp`, `CObjectContactCurveTriangle.cpp` | the tube contacts |
| `src/Main/CSystemAssemble.cpp`, `src/Main/CSystemData.h` | the coordinates of a connector on a curve marker |
| `python/exudyn/FEM/CMS.py` | `FEMinterface.CurveSamples`, the samples of `MarkerSuperElementCurve` |

## 2. The curve

A curve is a sequence of segments; segment $i$ covers $s \in [s_i, s_i + L_i]$ from $s = 0$. `Curve::Initialize` takes a
matrix with one row per segment, `[type, length, data...]`, padded with zeros (a non-zero padding is refused):

| type | segment | data | stored |
|---|---|---|---|
| 3, 5 | cubic, quintic polynomial | the $n + 1$ Bernstein control points of the position, then those of the director | the control points (for the box) and the coefficients of position and director in powers of $u = (s - s_i)/L_i$ (`PolynomialSegment`) |
| 1 | screw | $\mathbf{p}_0$, $\mathbf{R}_0$ (9 values by rows, checked to be a rotation), the curvature vector $\boldsymbol{\omega}$ in the frame | as given |

**Evaluation** (`Evaluate(segment, s, CurvePoint&)`): $\mathbf{r}$, $\mathbf{r}'$, $\mathbf{r}''$, $\mathbf{r}'''$, the frame
$[\mathbf{t}, \mathbf{n}, \mathbf{b}]$ with its derivatives by $s$, the curvature vector $\boldsymbol{\kappa}$ ($\mathbf{R}' =
\tilde{\boldsymbol{\kappa}}\mathbf{R}$) and $\boldsymbol{\kappa}'$, at any $s$, also beyond the ends of the segment, where
the polynomial or the screw continues.

- *Polynomial*: Horner on the power coefficients, scaled by $1/L_i^k$. `EvaluateFrame` normalizes $\mathbf{r}'$ with its
  two derivatives (`Normalize`), takes the part of the director $\mathbf{d}$ normal to $\mathbf{t}$ with two derivatives,
  normalizes it to $\mathbf{n}$, $\mathbf{b} = \mathbf{t} \times \mathbf{n}$, and $\boldsymbol{\kappa} = \frac{1}{2}\sum_i
  \mathbf{e}_i \times \mathbf{e}_i'$, $\boldsymbol{\kappa}' = \frac{1}{2}\sum_i \mathbf{e}_i \times \mathbf{e}_i''$, exact for an
  orthonormal frame. A director parallel to the tangent ($|\mathbf{d}_\perp| \le 10^{-12}|\mathbf{d}|$) returns false, any
  basis with the tangent and $\boldsymbol{\kappa} = \mathbf{0}$; the markers pass this on as `frameValid`.
- *Screw*: $\mathbf{R}(s) = \mathbf{R}_0 \exp((s - s_i)\tilde{\boldsymbol{\omega}})$ (`EXUlie::ExpSO3`), $\mathbf{r} = \mathbf{p}_0 +
  \mathbf{R}_0 \int_0^{s - s_i} \exp(\sigma\tilde{\boldsymbol{\omega}})\mathbf{e}_x\, d\sigma$ in closed form (`ScrewPosition`, a
  series below $\theta = |\boldsymbol{\omega}| s = 10^{-3}$), $\boldsymbol{\kappa} = \mathbf{R}\boldsymbol{\omega}$ constant,
  $\mathbf{r}^{(k+1)} = \boldsymbol{\kappa} \times \mathbf{r}^{(k)}$. The parameter is the arc length.

`EvaluateSegment` and `EvaluateFrame` are static: `MarkerBeamCurve` and `MarkerSuperElementCurve` build a cubic
`CurveSegment` from their control points at each evaluation and evaluate it the same way.

**Boxes** (`BoundingBox`): the box of the Bernstein control points of a polynomial, which contains its convex hull for
any degree; the cube of edge $L_i$ about the middle of a screw segment. **`JointJump(segment, k)`** is the norm of the
jump of $\mathbf{r}^{(k)}$ between the end of a segment and the start of the next.

**The closest point** (`ClosestPoint`, used by `cUtilities` and Python; the items use the functions of section 6): a
Newton iteration on $g(s) = (\mathbf{r} - \mathbf{x})\cdot\mathbf{r}'$, $g' = \mathbf{r}'\cdot\mathbf{r}' + (\mathbf{r} -
\mathbf{x})\cdot\mathbf{r}''$, the step limited to a quarter of the segment, continued in the neighbouring segment,
stopped at the ends of the curve; where $g' \le 0$ or there is no convergence in `maxIterations`, a restart from the
closest of `samplesPerSegment` + 1 points of the segment and its neighbours; the number of iterations, or -1.

**`BSplineSegmentWeights(parameters, weights)`**: the weights of the points $i-2, \ldots, i+3$ in the 4 Bernstein points of
segment $i$ of the cubic B-spline with knots at the parameters of the points, whose control points are the
quasi-interpolant $\mathbf{c}_m = a\,\mathbf{p}_{m-1} + (1 - a - g)\,\mathbf{p}_m + g\,\mathbf{p}_{m+1}$,
$a = -h_m^2/(3 h_{m-1}(h_{m-1} + h_m))$, $g = -h_{m-1}^2/(3 h_m(h_{m-1} + h_m))$ - for equal spacing
$(-\mathbf{p}_{m-1} + 8\mathbf{p}_m - \mathbf{p}_{m+1})/6$ - which reproduces cubic polynomials, so that the curve passes
the points within $O(h^4)$; the Bernstein points from the control points by knot insertion. Both flexible markers use
it (section 4).

A further segment type is a further type number in `Initialize` and `EvaluateSegment`; the markers and their users see
only the evaluation.

## 3. The marker interface

A curve marker has the type `Marker::Curve` and no point of its own: `ComputeMarkerData` returns the data of the
carrier for `MarkerRigidCurve`, and zero Jacobians (no columns) for the flexible markers. Its users call
`ComputeCurveData(segment, s, computeJacobian, CurveMarkerData&, configuration)`, which gives, all global: the position
and its derivatives by $s$, the frame, $\boldsymbol{\kappa}$, $\boldsymbol{\kappa}'$, `frameValid`, the velocity and the angular
velocity at fixed $s$, and in the current configuration only the Jacobians - `positionJacobian`, `rotationJacobian`,
`positionJacobian_s` (by $s$) and `curvatureJacobian` (of $\boldsymbol{\kappa}$ by the coordinates at fixed $s$, for the
locked rotations of the joint). A user moving along the curve adds $\mathbf{r}'\dot s$ itself.

**The marker is stateless**: the segment is an argument, and the marker evaluates that segment, also beyond its ends.
`FindCurveSegment(s)` and `SwitchCurveSegment(segment, s, hysteresis, jumps)` (the segment containing $s$ once $s$ has
left the current one by more than `hysteresis`, not at the ends of an open curve; the number of segments passed) are
the switching of the users (section 5). On closed chains both work modulo the period, `jumps` the shorter way round.

**The coordinates of a segment.** `GetCurveODE2Coordinates(segment, ltg)` appends the ODE2 coordinates on which the
segment depends, in the order of the columns of the Jacobians; `segment = -1` gives all coordinates of the curve.
`CObjectConnector::GetCurveSegment(localMarker)` returns the active segment of a user, and the assembly of the LTG lists
(`CSystemAssemble.cpp`) takes the coordinates of that segment instead of those of the marker; otherwise
`ComputeMarkerODE2LTGarray` takes all coordinates of the curve. `CurveCoordinatesDependOnSegment()` tells a user whether
a switch changes them. `GetCarrierMarkerNumber()` of `MarkerRigidCurve` is its marker underneath: the ODE1 and data
coordinates and the main-thread flag (for Python user functions) are those of the carrier.

`ComputeCurveJacobianDerivative(segment, s, force, forceJacobian_q, velocity_q)` gives the change of $\mathbf{J}^{\mathrm{T}}
\mathbf{f}$ and of the velocity with the coordinates at fixed $s$, for the analytic Jacobian of `ObjectContactCircleCurve`
(#3698); only `MarkerBeamCurve` has it (zero on the cables and on `ObjectANCFBeam`, whose curve points are linear in the
coordinates; the lever of `sectionOffset` on rigid-body nodes); the others return false, and the contact is then
differentiated numerically.

`mbs.GetMarkerCurveOutput(marker, s, segment, configuration, jacobians)` returns `ComputeCurveData` as a dict, with the
coordinates of the segment (`MainSystem.cpp`).

## 4. The three markers

| marker | carrier | the curve | the coordinates of a segment |
|---|---|---|---|
| `MarkerRigidCurve` | any rigid marker `markerNumber` (checked at Assemble: position and orientation, no curve marker) | `EGeometry::Curve` of `segments`, built in `AssembleCoordinates` and again after a parameter change, in the frame of the marker | those of the carrier marker, for every segment |
| `MarkerBeamCurve` | a chain `bodyNumbers` of `ObjectANCFCable`, `ObjectANCFCable2D`, `ObjectANCFBeam` (2 or 3 nodes), `ObjectBeamGeometricallyExact`, `ObjectBeamGeometricallyExact2D`, open or `closed` | the cubic B-spline of the nodes, one segment per pair of neighbouring nodes | those of the nodes of the segment map, at most 6 |
| `MarkerSuperElementCurve` | `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectSolidFEM`, `ObjectGenericODE2` | the cubic B-spline of samples, each a weighted mean of mesh nodes, one segment between two samples | the frame and the mesh nodes of the samples of the segment where the mesh nodes are nodes, else all coordinates of the body |

**`MarkerRigidCurve`** evaluates the curve in the frame and moves it: $\mathbf{r} = \mathbf{p} + \mathbf{A}\mathbf{r}_{loc}$,
the derivatives and the frame times $\mathbf{A}$, $\mathbf{v} + \boldsymbol{\omega} \times \mathbf{A}\mathbf{r}_{loc}$; the
position Jacobian $\mathbf{J}_p - \widetilde{\mathbf{A}\mathbf{r}_{loc}}\mathbf{J}_r$, its derivative by $s$
$-\widetilde{\mathbf{r}'}\mathbf{J}_r$, the curvature Jacobian $\mathbf{J}_r$ columns $\times\,\boldsymbol{\kappa}$ (the curvature
vector turns with the frame). Screw segments stay exact.

**`MarkerBeamCurve`.** `AssembleCoordinates` finds the carrier type from the first element (cable, 3D beam with slope
nodes, rigid-body nodes in 3D or 2D), lists the chain nodes - every node of an element but its last, the middle node of
a 3-node `ObjectANCFBeam` at half its length, the last node of an open chain - and their curve parameters, the
cumulated reference lengths of the elements. Per evaluation `BeamCurveSegmentNodes` builds the map of the segment, the 4
Bernstein points as combinations of at most 12 entries (a node value, or the slope of a cable node):

- interior: `BSplineSegmentWeights` over the virtual nodes $i-2, \ldots, i+3$;
- beyond the ends of an open chain: on cables the cubic Hermite polynomial of the end element (positions and slopes),
  on the beams the Lagrange polynomial through up to 4 end nodes, so that the ends are not straightened; a closed
  chain takes the nodes cyclically;
- with `elementShape` (#3700): the shape of the element of the segment instead of the B-spline - the cubic Hermite of
  the cable, the Lagrange polynomial through the nodes of the beams -, C1 at the nodes and through them.

The value of a node: the position on cables and on `ObjectBeamGeometricallyExact2D` (the director the constant
`director`); on `ObjectANCFBeam` the point $\mathbf{r} + y\,\mathbf{r}_{,y} + z\,\mathbf{r}_{,z}$ of `sectionOffset` and the
director $\mathbf{r}_{,y}$; on `ObjectBeamGeometricallyExact` $\mathbf{p} + \mathbf{R}[0, y, z]^{\mathrm{T}}$ and $\mathbf{R}\mathbf{e}_y$ -
so the director is the B-spline of the $y$-axes of the cross sections and the frame follows their twist. With
`referenceSegments` the curve is the exact reference curve at $s$ plus the B-spline of the nodal displacements, the
frame by `EvaluateFrame` from the summed derivatives. The Jacobians are the weights $W_e(s)$, $W_e'(s)$ of the entries
times the node Jacobians (through $\mathbf{G}$ on rigid-body nodes); the rotation Jacobian of the frame follows from the
change of the tangent and of the director, and `curvatureJacobian` from central differences of the frame by
$\mathbf{r}'$, $\mathbf{r}''$ and, on the beams, by $\mathbf{d}$, $\mathbf{d}'$.

**`MarkerSuperElementCurve`.** `AssembleCoordinates` collects the mesh nodes and weights of each sample
(`numberOfMeshNodes` per sample; equal weights by default), the reference curve, the period of a closed curve (the
length of the reference curve, or the last parameter plus the last spacing), and per segment the mesh nodes of its
samples, whose coordinates `CObjectSuperElement::InitializeMarkerCoordinates` gives as for the superelement markers
([superElements.md](superElements.md), section 4); `PostAssemble`, after the body has its modes, makes a
`SuperElementMarkerInterface` per sample and per segment with the columns of the segment. The segment map is that of
`BSplineSegmentWeights`; beyond the ends of an open curve the cubic through the 4 end samples. The samples are evaluated
as `MarkerSuperElementPosition` in the frame of the body; with `referenceSegments` the reference curve is given in the
body frame and turns with it, plus the B-spline of the sample displacements; the director is `director` in the body
frame. On `ObjectFFRFreducedOrder` the mesh nodes are no nodes, so every segment has the frame and all modal
coordinates. `FEMinterface.CurveSamples` embeds a curve in a mesh: per sample the `numberOfNodes` (at least 4) nearest
mesh nodes with the affine weights of least norm that reproduce the point (one node with weight 1 where the point is a
node), refused where they cannot reproduce it.

## 5. The users: the segment as a state

Every user keeps its **active segment** and its curve parameters in a data node and in members, and the segment does
not change during the Newton iteration of a step: a change would change the equations, and on a flexible carrier their
coordinates, between two iterations. The switch is in `PostNewtonStep`, after convergence:

- `SwitchCurveSegment` with `segmentHysteresis`; on a change, `PostNewtonFlags::UpdateLTGLists` if
  `CurveCoordinatesDependOnSegment()`, and the distance of the old, continued segment to the new one at $s$ as the
  error of the step (for the contacts in contact, times the contact stiffness), so that
  `discontinuous.iterationTolerance` decides whether the step is repeated;
- a jump over more than one segment is recorded as `segmentJump` in `exudyn.diagnostics.itemWarnings` (the joints);
- `CSystem` rebuilds the LTG lists of the item serially, with the lists of the numerical differentiation (#3757).

The member that holds the segment for the current configuration (`activeSegment`, initially -1: the segment of
`initialCurveCoordinate`, or of the start value in the data node) is not reset by a step reduction, so that the
coordinates of the item stay those of its segment; the other configurations read the segment from the data node (-1:
the segment that contains $s$).

**`ObjectJointCurve`** (`JointCurve.h` for what it shares with `ObjectJointCurve2D`): the data node is
`[segment, s]`; $s$ is the start-of-step value of data coordinate 1 plus the algebraic coordinate 0, its change in the
step (as `ObjectJointSliding`). The algebraic coordinates: 0 the change of $s$, 1-3 the force $\boldsymbol{\lambda}$, 4-6 the
torque multipliers with rotation constraints. The equations are those of the item page: $\mathbf{r}(s) - \mathbf{p}_{m0}$,
the locked axes $h_k = \mathbf{a}_i\cdot\mathbf{c}_j$ (turned by `twist` $\tau s$ about the tangent, curvature
$\boldsymbol{\kappa} + \tau\mathbf{c}_0$), and for $s$ the tangential balance $\mathbf{r}'\cdot\boldsymbol{\lambda} + \sum_k\mu_k\,
\partial h_k/\partial s - |\mathbf{r}'|\,f_{ax}$, or $s - s_p(t)$ with `curveCoordinateUserFunction`. The equation of
$s$ is no constraint unless $s$ is prescribed: `IsConstraintEquation(0)` is false then, so the initial accelerations take its residual and leave its
coordinate zero, and the checks of the initial conditions and of the drift leave it out; the reaction forces
(`ComputeReactionForcesConnector`) are $\mathbf{C}_q^{\mathrm{T}}$ of the constraints only. `ComputeJacobianAE` is analytic:
the curve Jacobians at the segment, $\partial\mathbf{c}_s/\partial\mathbf{q}$ from `curvatureJacobian`; with a prescribed
$s$ the row of $s$ in the ODE2 part is left out of the Newton matrix. `ObjectJointCurve2D`: 2 position equations and
the rotation about $z$, the rest shared.

## 6. The closest points of the contacts

`CurveContactFunctions.h`, all on the given segment continued, or with `switchSegments` (the visualization, and
`PostNewtonStep`) on the segment that contains the parameter in each iteration; at most 30 iterations, the tolerance
$10^{-13}$ of the curve range, the smallest step limit $10^{-3}$ of a mean segment:

- `ClosestCurvePoint(point)`: Newton on $(\mathbf{r} - \mathbf{x})\cdot\mathbf{r}'$, the step limited to the distance of the
  point from the curve over $|\mathbf{r}'|$, downhill by that limit where $g' \le 0$, $s$ clamped to an open curve.
- `ClosestPointsOfCurves`: Newton on the gradient of $\frac{1}{2}|\mathbf{r}_1(s_1) - \mathbf{r}_0(s_0)|^2$ in both parameters,
  the steps limited the same way; where the Hessian is not positive definite (parallel curves, a ring about an axis) $s_0$
  is kept and $s_1$ goes to the point of curve 1 closest to curve 0 there (`unique = false`); a parameter at the end
  of an open curve whose step points outward stays there and the other takes its own Newton step (#3683).
- `ClosestCurvePointToCircle`: Newton on $(\mathbf{r} - \mathbf{c}(\mathbf{r}))\cdot\mathbf{r}'$ with $\mathbf{c}(\mathbf{p})$ the
  point of the circle closest to $\mathbf{p}$ and its derivative.

The closest point is followed from the last step, not searched; a failure is recorded in
`exudyn.diagnostics.localIterations` (`closestPoint`, `closestPoints`) and the contact continues with the last iterate.
The boxes of the segments are not used by the items: a contact item has one pair of curves and follows its point.

## 7. The tube contacts

All take the law of the primitive contacts, `ContactPrimitiveForce` ([contactPrimitives.md](contactPrimitives.md)), with
friction and the impact models, or a contact force user function; the data node holds the segment and the parameters
of the closest point, the gap, the tangential velocity and the impact velocity; `PostNewtonStep` switches the segment
(section 5), the contact state and the friction regime as the primitive contacts do and recommends the step to the
instant of contact.

| item | geometry | data | Jacobian |
|---|---|---|---|
| `ObjectContactSphereCurve` | the sphere center against the closest point, gap $|\mathbf{r} - \mathbf{x}| - R_s - R_c$; the contact point in the middle of the gap, the tube velocity with the rotation of the curve frame | 5: segment, $s$, gap, $v_t$, $v_{imp}$ | numerical |
| `ObjectContactCurveCurve` | point contact at the closest points, weighted $1 - w_l$; line contact by `numberOfIntegrationPoints` (at most 32) midpoints of a window `lineContactLength` on curve 0, each projected on curve 1 and weighted by $w_l\,\Delta s\,|\mathbf{r}_0'|$, with `lineContactStiffness`; $w_l = 1$ below `lineContactAngle`, 0 above `pointContactAngle`, linear between (Meier, Wall, Popp, CMAME 315, 2017) | 7: two segments and parameters, gap, $v_t$, $v_{imp}$ | numerical |
| `ObjectContactCircleCurve` | the curve point closest to a circle of a rigid marker (axis, radius, `rimRadius`) | 5, as the sphere | analytic on `MarkerBeamCurve` (#3698): the closest point once, the linearized geometry with the change of $s$ from the closest-point condition, the law by central differences in its inputs, `ComputeCurveJacobianDerivative`; numerical with a user function, on the other curve markers and on a circle marker without Jacobian derivative |
| `ObjectContactCurveTriangle` | a line load: 4 Gauss points per segment at fixed parameters against a triangle or a planar quad of a rigid marker, one-sided, the edges not acting (#3699) | 3 per Gauss point (gap, $v_t$, $v_{imp}$) of every segment | on all coordinates of the curve; for a fixed face $-\sum w\,\mathbf{J}^{\mathrm{T}}(\partial\mathbf{f}/\partial\mathbf{r})\mathbf{J}$ and the same with $\partial\mathbf{f}/\partial\mathbf{v}$, by central differences of the point force, without the derivatives of $\mathbf{J}$ and the friction torques; numerical for a moving face |

The sphere, circle and tube-tube contacts take the coordinates of their active segments (`GetCurveSegment`);
`ObjectContactCurveTriangle` takes all coordinates of the curve and maps the columns of each segment into them
(`CurveColumns`).

## 8. Decisions

| decision | reason |
|---|---|
| the frame of the tangent and a director, no Frenet frame | the Frenet frame is undefined on straight parts and needs one more derivative |
| three markers on one curve class, the rigid curve on any rigid marker | a rigid curve is one rotation and translation per call and keeps exact screws; rigid bodies, nodes, kinematic-tree links and superelement frames need nothing of their own |
| one beam marker over the chain, the coordinates of the active segment | the smooth curve is built once, in the marker, not in every user; the Jacobians of a joint stay small |
| the marker stateless, the segment a state of the user, switched only after a converged step | a switch inside the Newton iteration changes equations and coordinates between iterations and does not converge |
| on flexible carriers the B-spline of the coordinates, the quasi-interpolant by default | continuity without constraints on the body, which would stiffen it; the plain control points would lie off the nodes by $h^2/(6R)$ |
| polynomial segments in Bernstein form | the box of the control points bounds any degree |
| no screw-spline segment type (exact screws with continuous curvature) | quintic splines approximate circles well enough: the curvature of a closed quintic `SplineCurve` through 16 points of a circle within $3.6\cdot10^{-5}$ of $1/R$; transitions make a line and an arc C2 |

## 9. Tests

`curvesTest.py` (the segments, the frame, boxes, closest point, `JointJump`), `markerRigidCurveTest.py`,
`markerBeamCurveTest.py` (cables, open and closed, unequal elements, the reference curve), `markerBeamCurveBeamsTest.py`
(`ObjectANCFBeam` with 2 and 3 nodes, `ObjectBeamGeometricallyExact`), `markerBeamCurveBeam2DTest.py`,
`markerBeamCurveElementShapeTest.py` (`elementShape` equal to the element to $4\cdot10^{-16}$),
`markerSuperElementCurveTest.py` (a cantilever of tetrahedra against the beam), `jointCurveTest.py`,
`jointCurveTracksTest.py` (closed tracks of C1, C2 and C4, the jumps of the angular velocity and acceleration),
`jointCurve2DTest.py`, `contactSphereCurveTest.py`, `contactCurveCurveTest.py`, `contactCurveCurveFrictionTest.py`,
`contactCircleCurveTest.py`, `contactCurveTriangleTest.py`; the examples `curveMarkersDemo.py`, `rollerCoaster.py`,
`rollerCoasterFlexible.py`, `flexibleBeamsFalling.py`.
