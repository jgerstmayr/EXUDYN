# Markers for 3D curves

The evaluation of revision2026c step RG23.1: markers that give a curve in space - rigid, or on a deformable body
(beams, `ObjectFFRFreducedOrder`, `ObjectSolidFEM`) - for sliding joints, rigid guides and curve contact. It continues
RG9.7 (#2980, a general marker for the shape of a body) for curves; surfaces are in `surfaceMarkers.md` (RG24).

## 1. The request

Maintainer 2026-11-21, for 1.14:

- markers for 3D curves, rigid and flexible (on beams, `ObjectFFRFreducedOrder`, tetrahedra), like
  `MarkerBodyBeamShape`, with one concept for all of them;
- the geometry: cubic or quintic, position and rotation fields, the continuity of tangents and rotations (a roller
  coaster); as an option exact circles and helices by a screw motion (Lie groups), possibly of higher order, so that the
  curvature is continuous as well;
- used for sliding joints, rigid curves, sliding along rigid bodies, contact, curve-curve contact (at least with
  cylinders); bounding boxes for the contact search;
- local Newton iterations are new to the items: a debug mode that records their failures, thread-safe, limited in
  number;
- the single contact items are the simple, accessible versions of what goes into the future contact module
  (`futureContactModule.md`): efficient in their basic computation, but without search trees or tuned parallelism.

Maintainer 2026-11-11 (RG9.14): a general curve joint, along a curve of 3rd or 5th order in space with a screw motion
as an option, comes together with the curve markers on deformable bodies (`docs/dev/internals/helicalJoint.md` keeps the
analysis of the point on a helix).

## 2. What exists

| item | what it gives | limits |
|---|---|---|
| `MarkerBodyBeamShape` | the 12 or 18 coordinates of one element of `ObjectANCFCable`/`ObjectANCFBeam`, the element length | the joint evaluates the shape functions itself; on `ObjectANCFBeam` the axis is linear in each element, so the tangent jumps between elements |
| `MarkerBodyCable2DShape`, `MarkerBodyCable2DCoordinates` | equidistant points, or the 8 coordinates, of `ObjectANCFCable2D` | 2D, one object type; helpers stored in `angularVelocityLocal` and `jacobianDerivative` of `MarkerData` |
| `ObjectJointSliding` | a point sliding along a chain of elements; the coordinate is algebraic, an increment per step | element switching in `PostNewtonStep` with `UpdateLTGLists`; equal element lengths assumed; the warning at the ends through a non-atomic global flag |
| `ObjectContactCurveCircles` | 2D straight segments in the frame of a rigid marker against circles | see `contactCurveCircles.md` (RG9.15) |
| GeneralContact, ANCF cable 2D | bounding boxes from the cubic polynomials, contact segments from polynomial roots | 2D only |
| Python | `CreateReevingCurve` (lines and arcs in 2D), `robotics.motion.ProfileCartesianSpline` (natural cubic splines) | no space curves with frames |

There is no curve class in the C++ code: "Hermite" there means the ANCF shape functions. The beams interpolate
differently: `ObjectANCFCable` cubic Hermite positions (C1 across elements, no torsion), `ObjectANCFBeam` a linear axis
with directors, `ObjectBeamGeometricallyExact` on SE(3); `ObjectFFRFreducedOrder` has positions only at the mesh nodes,
`ObjectSolidFEM` TET4/TET10 shape functions inside the elements.

## 3. Literature

- **Continuity.** Ambrosio, Antunes, Pombo, *On the requirements of interpolating polynomials for path motion
  constraints*, in Kecskemethy, Geu Flores (eds.), Interdisciplinary Applications of Kinematics, Springer 2015,
  doi:10.1007/978-3-319-10723-3_19: a constraint that prescribes the rotation of a body relative to the moving frame of
  a curve needs the 4th derivative of the curve by arc length - quintic or higher in principle; cubic splines work in
  practice with constraint stabilization. Pombo, Ambrosio, *General spatial curve joint for rail guided vehicles*,
  Multibody Syst. Dyn. 9 (2003): the joint on the Frenet frame. The fourth derivative belongs to the Frenet frame, which
  depends on $\mathbf{r}''$ itself (section 4.2).
- **Frames.** Bishop, Amer. Math. Monthly 82 (1975): the rotation-minimizing frame, defined wherever the tangent is,
  while the Frenet frame is undefined at an inflection ($\kappa = 0$). Wang, Juettler, Zheng, Liu, ACM TOG 27 (2008),
  doi:10.1145/1330511.1330513: the double-reflection method, 4th order, with a prescribed end twist.
- **Rotations and screws.** Park, Ravani, ACM TOG 16 (1997): C2 splines on SO(3). Mueller, *Screw and Lie group theory in
  multibody kinematics*, Multibody Syst. Dyn. (2018): the constant-twist curve $\exp(s\,\boldsymbol{\xi})$ is a geodesic
  of every left-invariant metric - lines, circles and helices exactly. Pythagorean-hodograph curves (Farouki; Choi, Han,
  CAGD 19, 2002) have a closed-form arc length and a rational adapted frame, but are harder to construct.
- **Sliding on flexible bodies.** Sugiyama, Escalona, Shabana, Nonlinear Dyn. 31 (2003): the curve parameter as an extra
  variable; Hong, Ren, Multibody Syst. Dyn. (2011): ALE sliding joint; Pechstein, Gerstmayr, Multibody Syst. Dyn. 30
  (2013): axially moving ANCF beam.
- **Curve-curve contact.** Wriggers, Zavarise (1997): point contact by a closest-point projection, not unique for
  small crossing angles and nearly parallel beams. Meier, Popp, Wall, CMAME 308 (2016) and Meier, Wall, Popp, CMAME 315
  (2017), doi:10.1016/j.cma.2016.11.028: line contact near parallel, point contact at large angles, blended; a two-stage
  search; a step limit relative to the radius. Konyukhov, Schweizerhof (2008): the projection is unique where the
  Hessian of the distance is positive definite. Litewka (2007): smoothing over element boundaries.

Not found: a paper by Kecskemethy himself on the continuity of such curves; the reference above is in a volume he
edited. The maintainer may know the paper meant.

## 4. The concept

### 4.1 One curve: reference geometry plus a field that is linear in the coordinates

A curve on a body is

$$
\mathbf{r}(s, \mathbf{q}) = \mathbf{p}_r(\mathbf{q}) + \mathbf{A}_r(\mathbf{q}) \sum_j B_j(s) \left(\mathbf{c}_{j0} +
\mathbf{T}_j \mathbf{q}_f \right),
$$

with the basis functions $B_j(s)$ of the segment that contains $s$, the control data $\mathbf{c}_{j0}$ of the reference
curve, a sparse constant matrix $\mathbf{T}_j$ that maps the flexible coordinates $\mathbf{q}_f$ of the body to the
change of the control data, and the frame $(\mathbf{p}_r, \mathbf{A}_r)$ of the body if it has one. This one form
covers:

| carrier | frame | $\mathbf{T}_j$ |
|---|---|---|
| rigid body (any body with a rigid marker) | the marker frame | none: a rigid curve |
| `ObjectFFRFreducedOrder` | the floating frame | the modes at the curve's points (precomputed, like `precomputeMarkerModes`): independent of the mesh size |
| `ObjectSolidFEM`, `ObjectGenericODE2` | none, or the reference node | the shape functions of the elements at the embedded points of the curve, a few mesh nodes per point |
| `ObjectANCFCable` | none | the identity on the nodal positions and slopes: the curve is the beam axis |

The control data at a curve node are the position and its derivatives by $s$ up to the order of the segment; the
derivatives of the displacement come from a linear operator on the displacements of the curve points (a C2 spline
fit, or the gradient of the finite element field), precomputed in Python. A curve on a mesh follows the deformation of
the mesh where it is embedded; it does not add stiffness. `ObjectBeamGeometricallyExact` is nonlinear in its rotation
parameters and gets its own evaluation of the SE(3) interpolation, later.

The marker evaluates at a curve coordinate $s$: $\mathbf{r}$, $\mathbf{r}'$, $\mathbf{r}''$ (and $\mathbf{r}'''$ for a
frame locked to the curve, section 4.2), the frame $\mathbf{R}(s)$, the velocity, the Jacobians by $\mathbf{q}$ and the
derivatives of these by $s$ - the interface RG9.7 asked for: positions at varying local coordinates with their
Jacobians. A joint or contact calls the marker at its own $s$, so the shape-function code is in the marker and not in
every joint, unlike `MarkerBodyBeamShape`.

**The coordinates of a segment.** A curve over many beam elements or a long mesh depends on many coordinates, of which
a segment uses a few. The marker gives the coordinate subset of the active segment, as `MarkerSuperElementRigid` gives
its mesh nodes since RG22.2.5, and the joint switches the segment in `PostNewtonStep` with `UpdateLTGLists`, as
`ObjectJointSliding` does. So the Jacobian of a joint stays small.

### 4.2 Segments and continuity

**Segment types:**

- **polynomial**, cubic or quintic, stored in Bernstein (Bezier) form; Hermite data (position and derivatives at the
  ends) are converted when the curve is built;
- **screw**: $\mathbf{H}(s) = \mathbf{H}_i \exp(s\,\boldsymbol{\xi}_i)$ with a constant twist - a line ($\boldsymbol{\omega} = 0$), a circular arc
  (pitch 0) or a helix, exact in position, frame, curvature and torsion; for rigid curves.

**What each use needs.** With the arc length $s$, the tangent $\mathbf{t} = \mathbf{r}'$, and the frame built from the
tangent:

| use | needs | so the curve must be |
|---|---|---|
| a point on the curve (position constraint) | $\mathbf{r}$, $\mathbf{r}'$ in the Jacobian | C1 (G1): the constraint force is continuous; at a C0 corner the reaction jumps |
| a frame locked to the curve (orientation constraint), continuous angular velocity | $\boldsymbol{\omega} = \dot s\, \boldsymbol{\kappa}(s)$, so $\mathbf{r}''$ | C2 (curvature continuous); otherwise the angular velocity jumps at a joint of segments - an impact |
| continuous angular acceleration (the jerk of a roller coaster) | $\mathbf{r}'''$ | C3 |
| a Frenet frame | one more derivative each | C3 for $\boldsymbol{\omega}$, C4 for the angular acceleration (the 4th derivative of Ambrosio et al.), and undefined where $\kappa = 0$ |

So the frame is not the Frenet frame but the tangent plus a **director**: a second vector field $\mathbf{d}(s)$,
interpolated like the position (for a rigid curve given with it, on a mesh embedded with it), and
$\mathbf{R} = [\mathbf{t}, \mathbf{n}, \mathbf{t} \times \mathbf{n}]$ with $\mathbf{n}$ the part of $\mathbf{d}$ normal
to $\mathbf{t}$. A roll angle of the track is a rotation of the director. The Python constructor computes a
rotation-minimizing director by double reflection (Wang et al.) when none is given, with the end twist as an option for
closed curves.

**Cubic or quintic.** A cubic spline interpolated globally (a C2 spline through the points) is C2 already - curvature
continuous - at the cost of the cubic; it is enough for a frame locked to the curve. Quintic segments give C2 with
local control (position, tangent and curvature at each node) and C3/C4 as a global quintic spline - for the
roller-coaster case where the angular acceleration must be continuous. The marker takes both; the degree is a property
of the segment. The continuity comes from how the curve is built (the Python constructors), and the marker checks it at
the joints and can report it.

**Exact arcs and helices.** A cubic Bezier quarter circle deviates by $2.7 \cdot 10^{-4}$ of the radius, a 45 degree arc by
about $4 \cdot 10^{-6}$ (the error falls with the 6th power of the angle); quintic segments by far less. The screw segment is
exact, but two screw segments of different curvature meet with G1 only - the curvature jumps from a line into an arc,
as in a track without a transition curve. A transition is a quintic segment that matches the curvature at both ends (the
role of the clothoid in track design). Higher-order screw splines (De Casteljau on SE(3) with exp and log, Mueller's
2025 preprints) would give exact screws and C2 in one type; they cost logarithms in every evaluation and are an option
for later, after the polynomial and screw segments are measured.

### 4.3 Bounding boxes and the closest point

**Bounding boxes.** A segment in Bernstein form lies in the convex hull of its control points, for any degree, so the
box of the control points bounds a quintic as well as a cubic; subdivision by De Casteljau tightens it. The concern
that quintics are hard to bound does not apply in this form. A screw segment is bounded by its cylinder. A curve on a
deformable body updates the control points with the coordinates, $\mathbf{c}_j = \mathbf{c}_{j0} + \mathbf{T}_j
\mathbf{q}_f$, and the box with them, a cheap linear update.

**The closest point** of a point to a polynomial segment is a root of a polynomial of degree $2n - 1$ (5 for a cubic, 9
for a quintic); `EXUmath::PolynomialRoots` exists (GeneralContact uses it for the ANCF cables in 2D). For the cubic in
2D and the planar cases the roots are cheap and robust. In 3D, and for two curves (two parameters), a local Newton
iteration on the squared distance, as a minimization: started from the previous step's parameters (stored in a data
node), or from the segment pair of the coarse search; the step limited relative to the radius (Meier et al.); clamped to
the segment and continued in the neighbouring segment; the Hessian checked for positive definiteness - non-unique
otherwise (nearly parallel curves) - and a fallback to sampling with a few starts. A failure is reported (section 5),
never turned silently into "no contact".

### 4.4 The users

- **`ObjectJointCurve`** (name to be decided): a point, or a frame, of a body on a curve marker; the curve coordinate as
  a coordinate of the joint (algebraic, as in `ObjectJointSliding`, or ODE2 with a data node for the segment); the
  position (2 equations normal to the curve, or 3 with a prescribed $s$), the rotations about tangent, normal and
  binormal lockable separately, as in ObjectJointHelicalZ (RG9.14); the screw option, coupling the rotation about the
  tangent to $s$. It also covers a rigid body sliding along a rigid guide (a rail, a roller coaster) and a sleeve on a
  beam. `ObjectJointSliding` stays.
- **A tube against spheres and circles**: a curve with a radius against spheres (or circles) of rigid markers - the
  3D successor of `ObjectContactCurveCircles`, with the closest point of section 4.3.
- **Curve against curve**, two tubes (beams as cylinders): point contact at the closest points for large crossing
  angles, line contact by integration points along one curve projected on the other for near-parallel curves (Meier
  et al.), the switch by the angle with a blend; tests: crossing cylinders (analytic), parallel cylinders, a wire wound
  on a cylinder (the non-unique case).

The contact items follow the contact primitives of RG9.12 (`ContactPrimitiveForce.h`: the force law, the impact model,
the user functions, the drawing) and keep a fixed number of contact points per item, with the brute force over segment
pairs filtered by the boxes; the search tree and the parallel layout are the contact module's (`futureContactModule.md`
sections 4 and 8).

## 5. Recording the failures of local iterations

Local iterations so far: `RootOfPolynomial` in `CObjectContactConvexRoll` (a one-time warning through a global flag),
`CommonTangentOf2Circles` (a bool or an exception), GJK/EPA (a `converged` flag that triggers a refinement), the ends of
`ObjectJointSliding` (a one-time warning through a non-atomic global flag). With the curve and surface items they become
common.

**Proposed**: `exu.special.diagnostics` (not the simulation settings, which the item functions do not see, and since the
recording acts outside the solver routines, CODING_STYLE.md section 1):

- `localIterationLevel`: 0 off (default, no cost but one branch), 1 count and record, 2 also print a line per failure,
  rate-limited;
- `maxRecords` (default 100000): the records beyond are counted but not stored, so long runs do not slow down and the
  count still says how many occurred;
- each record: the item type and number, a failure id from an enumeration (`NoConvergence`, `Diverged`,
  `OutOfSegment`, `IndefiniteHessian` (non-unique), `Singular`), the iterations, the last residual, the simulation time,
  the system number;
- thread-safe without a lock: a preallocated array, a slot claimed by an atomic `fetch_add` on the counter, written by
  the thread that owns it; the counts per failure id atomic as well;
- `exu.special.diagnostics.GetLocalIterationRecords()` (a list of dicts, or arrays) and `ResetLocalIterationRecords()`;
  the solver prints a summary line at the end of a simulation when records exist and `localIterationLevel > 0`.

The existing one-time warnings move onto it: the global flags are not thread-safe and say nothing about how often it
happened.

## 6. Sub-steps

| step | content |
|---|---|
| RG23.1 | this evaluation |
| RG23.2 | the curve geometry in C++ (polynomial segments in Bernstein form, cubic and quintic; screw segments; the director frame; derivatives up to the third; boxes; the closest point by roots and by local Newton) and its Python constructors (C2 cubic and quintic splines through points, from screws, Hermite data, a rotation-minimizing director); tests in `cUtilities` |
| RG23.3 | `exu.special.diagnostics`: the records of local iterations, and the existing ones (ConvexRoll, CommonTangentOf2Circles, GJK/EPA, ObjectJointSliding) on it |
| RG23.4 | the curve marker on rigid bodies, with the marker interface for a varying $s$ (position, frame, derivatives by $s$, Jacobians, the coordinate subset of a segment) |
| RG23.5 | `ObjectJointCurve`: the point and the frame on a curve, the locks, the screw option; tests: a point on a helix (analytic), a body on a closed C1, C2 and C3 track (the jumps of the angular velocity and acceleration measured), a guide example |
| RG23.6 | the curve marker on flexible bodies: `ObjectANCFCable`, `ObjectFFRFreducedOrder` (modes at the curve points), `ObjectSolidFEM` (embedded points), with the constructors in `FEMinterface`; tests against `ObjectJointSliding` on the cable and a curve on a bending solid |
| RG23.7 | contact of a tube with spheres and circles, and of two tubes (point and line contact); tests: crossing and parallel cylinders, a wire on a cylinder |
| RG23.8 | the theory section of the manual (curves, frames, continuity), examples (a roller coaster, a sleeve on a beam), and the decision on RG9.7 (#2980) |

Questions to the maintainer:

1. One marker type with the carrier given by the body (the C++ dispatches by the object type), or a marker per carrier
   (`MarkerBodyCurve`, `MarkerSuperElementCurve`, `MarkerBeamCurve`) - the first is simpler to use, the second matches
   the existing marker families. Recommended: one marker for rigid bodies and one for superelements and beams, both on
   the same curve class.
2. Is the director frame (tangent plus an interpolated second vector, rotation-minimizing by default) the frame wanted,
   or should a Frenet frame be offered as well (undefined at inflections)?
3. The higher-order screw splines (exact helices with continuous curvature in one type): later, after the polynomial and
   screw segments - agreed?
