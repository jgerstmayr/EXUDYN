# Curves for beams

`curves.CurveBuilder` and `beams.GenerateBeamElementsAlongCurve` inside: the state of the builder, its pieces and their
continuity, the orientation, the nodes of each beam type along a curve, the stress-free reference, the limits. What a
user does is in the manual, [Curves in space](../../manual/theoryCurves.md) (section *Curves built piece by piece*), and
on the pages of [exudyn.curves](../../generated/pythonUtilities/curves.md) and
[exudyn.beams](../../generated/pythonUtilities/beams.md).

## 1. The layers

- **The curve** is the matrix of the segments of `exudyn.curves`, one row each: screw segments (`LineSegment`,
  `ArcSegment`, `HelixSegment`, `ScrewSegment`), exact in position, frame, curvature and torsion, and polynomial segments
  (`PolynomialSegment`, `HermiteSegment`, `TransitionSegment`) with a position and a director in Bernstein form; column 1
  of a row is the length of the segment. `cUtilities.Curve` evaluates it (`Evaluate`, `FindSegment`, `Length`); the
  curve markers (`MarkerRigidCurve`, `MarkerBeamCurve` as `referenceSegments`) take it directly. The curve in C++ and
  the markers are in [curves.md](curves.md).
- **The builder** `CurveBuilder` (`python/exudyn/curves.py`) makes that matrix piece by piece; it knows no items.
- **The elements** `GenerateBeamElementsAlongCurve` (`python/exudyn/beams.py`) put the nodes of a chain of beam elements on
  the curve.

The frame of the curve is $[\mathbf{t}, \mathbf{n}, \mathbf{b}]$: the unit tangent, the director $\mathbf{n}$ - the part of
the director field normal to the tangent, the local $y$-axis of a cross section - and $\mathbf{b} = \mathbf{t} \times
\mathbf{n}$. So the frame of the curve is the frame of the cross section of a beam on it.

## 2. The builder

The state of a `CurveBuilder`: the end of the curve built so far - its position, its frame and its second derivative by
the arc length (`State()`) - the rows of the segments, `joints` (the curve parameters of the joints of the pieces,
starting with 0), `closed`, `deviations` (one per `Function` piece) and the start, for `Close`. Each piece makes rows that
start with the current position and frame; `_Add` appends them and takes the end state of the last row with
`CurveState`. `Segments()` returns `CurveMatrix(rows)`, `Length()` the last joint. The methods return the builder, so the
pieces chain: `c.Line(1.).Arc(...).Line(1.)`.

| piece | rows | how |
|---|---|---|
| `Line(length)` | one screw | the curvature vector 0 |
| `Twist(angle, length)` | one screw | straight, the curvature vector $[\theta/L, 0, 0]$ in the frame: the director turns about the tangent |
| `Arc(radius, angle, bank)` | one screw | the curvature vector $[0, -\sin\beta, \cos\beta]/R$: bends towards $\mathbf{n}$ turned by `bank` $\beta$ about the tangent ($\beta = \pm\pi/2$ towards $\pm\mathbf{b}$), the frame turning with the arc without twist |
| `Helix(radius, pitch, turns, bank, rightHanded)` | one screw | with $c = \mathrm{pitch}/2\pi$ and $h = r^2 + c^2$: curvature $r/h$, torsion $\pm c/h$, length $2\pi\,\mathrm{turns}\sqrt{h}$; the director is the principal normal towards the axis, the frame of the screw, its start frame turned by `bank` |
| `Transition(length, radius, bank)` | one quintic `HermiteSegment` | from the current curvature to $1/R$ towards the director turned by `bank` (or to 0 for `radius=None`), the curvature changing linearly as along a clothoid; the end position and frame from integrating the clothoid by 400 midpoint steps, the segment with the second derivatives and the directors of both ends |
| `Points(points, frames, twist)` | one quintic `HermiteSegment` per interval | at each point the tangent and the second derivative of the circle through it and its neighbours (`_CircleDerivatives`); at the start the state of the previous piece, for a first piece the circle through the first three points; at the last point the circle through the last three, turned to its end; the length of a segment $c\,\varphi/(2\sin(\varphi/2))$ from its chord $c$ and the angle $\varphi$ between its end tangents. Circles and straight lines through equally spaced points are kept to round-off |
| `Function(r, t0, t1, tolerance, twist, maxSegments)` | quintic `HermiteSegment`s | see below |
| `Close()` | one quintic `HermiteSegment` | from the current end back to the start, with the position, tangent, second derivative and director of both ends; sets `closed` |

**`Function`**: a curve $\mathbf{r}(t)$ given as a Python function. Its first derivative is exact if $\mathbf{r}$ is written
with `exu.symbolic.Real` (called with a symbolic variable and differentiated with `Diff`), else by central differences
with the step $10^{-5}|t_1 - t_0|$; the second derivative by central differences of the first. The arc length $s(t)$ by
5-point Gauss on 512 intervals, $t(s)$ by Newton on it. The points at equal arc length, with their tangents and their
second derivatives by the arc length, make a quintic Hermite spline whose curve parameter is the arc length; starting
from 4 segments, the number is doubled until the largest deviation from $\mathbf{r}$ at the middles of the segments is below
`tolerance` (or `maxSegments` is reached), and the deviation is appended to `deviations`. The curve is moved so that
$\mathbf{r}(t_0)$ lies at the current position; its tangent there is that of $\mathbf{r}$, so the joint is smooth only if
$\mathbf{r}$ starts along the current tangent.

**Continuity.** Every piece starts with the end position and frame of the previous one, so the curve is C1 in position,
tangent and director at all joints by construction - except at the start of a `Function` piece, whose tangent is that
of $\mathbf{r}$. The curvature is continuous inside `Points` and `Function` (C2 splines), at the start of `Points` (it
takes the second derivative of the previous piece), at both ends of a `Transition` and at the closing joint of `Close`;
at the start of `Function` it is that of $\mathbf{r}$, and between a line and an arc it jumps, and a `Transition` placed between them removes the jump. The
builder does not insert transitions itself: a transition changes the geometry of the pieces after it, so it is a piece
the user places.

## 3. The orientation

The director of a piece through points (`_Directors`):

- **rotation-minimizing** by default (`RotationMinimizingDirectors`, from the current director): no turning about the
  tangent, so a curve that needs no twist needs no input;
- with `up` given to the builder, the part of `up` normal to the tangent at each point; without a `rotationMatrix`, it
  also sets the frame at the start;
- with `frames` of `Points`, the second column of each rotation matrix or homogeneous transformation (the first column
  the tangent there).

A `twist` angle of `Points` and `Function` is added on top, distributed over the points by their chord length. The screw
pieces carry their own frame: a line and an arc keep the director without twist, a helix has its principal normal,
`Twist` turns it. There is no Frenet mode: the Frenet frame is undefined on every straight part and flips at an
inflection point.

## 4. Beam elements along a curve

`GenerateBeamElementsAlongCurve(mbs, curve, beamTemplate, numberOfElements=None, globalElementMaxLength=None,
nodesAtJoints=True, closed=None, nodeType, gravity, groundConstraintsStart, groundConstraintsEnd, addCurveMarker=False)`:

- **The curve**: a `CurveBuilder` (its `joints` and `closed`) or a segment matrix (the joints at its segment ends, open).
- **The discretization**: one of `numberOfElements` (distributed over the pieces by their lengths, at least one per
  piece, then corrected to the sum) or `globalElementMaxLength` (the elements of each piece of equal length, not longer);
  with `nodesAtJoints=False` the whole curve is one piece. The element ends are at equal curve parameters within each
  piece; a 3-node element (`ObjectBeamGeometricallyExact2D`, `ObjectANCFBeam` with three `nodeNumbers` in the template)
  has its middle node at the middle parameter.
- **The nodes**: at the parameter $s$, `Curve.Evaluate` gives the position $\mathbf{r}$, $\mathbf{r}'$ and the frame
  $\mathbf{A} = [\mathbf{t}, \mathbf{n}, \mathbf{b}]$, and `_BeamNode` makes the node of the type:

| beam | node | its coordinates from the curve |
|---|---|---|
| `ObjectANCFCable2D` | `NodePoint2DSlope1` | position, slope $\mathbf{r}'$ in the plane |
| `ObjectANCFCable` | `NodePointSlope1` | position, slope $\mathbf{r}'$ |
| `ObjectANCFBeam` | `NodePointSlope23` | position, $\mathbf{n}$, $\mathbf{b}$ |
| `ObjectBeamGeometricallyExact2D` | `NodeRigidBody2D` | position, the angle of $\mathbf{t}$ |
| `ObjectBeamGeometricallyExact` | rigid body node of `nodeType` (`GetRigidBodyNode`) | position, $\mathbf{A}$ |

  The element length is the parameter length, so the slopes of the ANCF cables are consistent with `MarkerBeamCurve`
  on the same curve. The 2D beams need a curve in the $x$-$y$ plane (checked at each node).
- **The stress-free reference**: the ANCF elements get `strainIsRelativeToReference = 1`; `ObjectBeamGeometricallyExact2D`
  gets `includeReferenceRotations = True` and, per element, the `referenceCurvature` of the angle between its end tangents
  over its length, the 2-node element the length of its chord, so that its axial strain at its one integration point
  vanishes; `ObjectBeamGeometricallyExact` takes the relative motion of its nodes as reference anyway.
- **Closed curves** (`closed`, by default that of the builder): the last element ends at the first node.
- `gravity` as a load per element, `groundConstraintsStart/End` as `CoordinateConstraint`s of the chosen coordinates of
  the first and the last node, and with `addCurveMarker` a `MarkerBeamCurve` on the elements with the curve as
  `referenceSegments` (and `closed`).

It returns `nodes`, `elements`, `nodePositions`, `constraintObjects`, `loads`, `curveParameters` (the $s$ of the nodes) and
`curveMarker`. The nodes take the values of the segment matrix: a curve of `Function` reaches the elements as its spline,
within its recorded deviation.

**`GenerateBeamElementsAlongLine`** places the elements of a straight line from two points, for all beam types including
`ObjectALEANCFCable2D` (its ALE node from the template), with `axisY` for the cross section and `nodeNumberStart/End` to
join other beams; it shares `_BeamNode` with the curve, not the rest. `GenerateBeamElementsAlongCurve` takes no
`ObjectALEANCFCable2D`.

## 5. What it does not do

- **Kinks** (C0 joints): a node has one frame, so a corner is two chains joined by a joint or a shared node with a rigid
  link, built by hand.
- **Branches and networks** (T-joints, frames of trusses): a set of curves with coupled end nodes, not one curve.
- **Symbolic curves in the C++ curve**: the segment rows are polynomials and screws; a function reaches the curve markers
  and the elements only as the spline of `Function`.
- **The axis between the nodes** follows the interpolation of the element - a cubic for the ANCF cable, linear or
  quadratic for `ObjectANCFBeam`, the element's own for the geometrically exact beams -, not the curve; the error is that
  of the discretization. An element length from a curvature tolerance ($h \approx \sqrt{8\,\delta/\kappa}$ for a sagitta
  $\delta$) is not offered.
- **The 3-node `ObjectBeamGeometricallyExact2D`** keeps a small residual in the curved reference: $1.6\cdot10^{-7}$ m of
  displacement in the quarter circle of the test without load; its quadratic axis through three points of the arc with
  the parameter length does not have a unit slope at the integration points, but a length from the slope at the Gauss
  points did not remove it, so the cause is open.
- **3D reeving geometry**: the common tangent of two sheaves in different planes needs a small Newton iteration per span
  (two angles); the coplanar sheaves have the closed form of `beams.CreateReevingCurve`.

## 6. Decisions

- The builder in `exudyn.curves`, the elements in `exudyn.beams`, the builder independent of items - rather than one class
  that builds both, as `shells.ShellMesh` does - so that the same curve serves the curve markers and the elements. As in
  common FEM codes (Abaqus, ANSYS), the geometry is defined independently of the elements, the orientation is a direction
  projected normal to the tangent, the mesh a number or a size of elements per piece with nodes at the ends of the
  pieces.
- The curve stays the segment matrix; symbolic curves enter as quintic splines with a reported deviation, rather than as
  a symbolic curve type in C++, which would be large and serve only the rigid curves.
- The orientation by the rotation-minimizing director (the default), an up-vector or given frames, plus a twist; no Frenet
  mode.
- The discretization by a number of elements or one `globalElementMaxLength` (None by default, so that other options can
  follow), nodes at the joints by default.

## 7. Tests

`TestModels/beams/curveBuilderBeamsTest.py`:

- a line, a transition, an arc, a transition, a line, a helix, points and a twist: the jumps of position, tangent and
  frame at all joints below $3\cdot10^{-15}$, of the curvature at the joints with a transition about $10^{-13}$;
- `Points` on a half circle keep the radius (9 points: $1.6\cdot10^{-7}$); `Function` of a helix has its arc length;
  `Close` closes a curve;
- a quarter circle of each beam type (both orders of `ObjectBeamGeometricallyExact2D` and `ObjectANCFBeam`), clamped:
  stress-free without load, and under a tip force the deflection against Castigliano, $(3\pi/4 - 2) F R^3/EI$ (the
  cables and the 3-node elements to 0.06 %, the 2-node `ObjectANCFBeam` and `ObjectBeamGeometricallyExact` to 0.5 %);
- a closed ring of geometrically exact beams with its curve marker: the marker on the reference curve.
