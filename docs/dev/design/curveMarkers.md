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

Maintainer 2026-11-21, on the first version of this note:

- agreed: the reference curve plus a deformation linear in the coordinates; the bounding boxes from the control points;
  the frame of the tangent and a director (a Frenet frame would not work); the higher-order screw splines later, but so
  that they can be added without a restart - possibly for rigid bodies only, and as separate markers;
- open: how the continuity is achieved on ANCF elements and meshes, where it may stiffen the curve - could the terms of
  4th and 5th order carry it independently? (section 4.6);
- the marker kinds need an evaluation: probably different ones for rigid bodies, for superelements and meshes, and for
  beams (and plates); beams and plates have local coordinates like rigid bodies and could share their marker, rigid
  bodies being much more efficient (section 4.5);
- the recording of failures as `exu.diagnostics`, also for other diagnostics (section 5);
- the literature matters where it can be built on (section 3.1);
- no steps in the plan until this note has converged; the proposals stay here (section 6).

Maintainer 2026-11-22, on the second version:

- the three marker kinds of section 4.5, with the names proposed; the rigid curves are much faster than those on
  beams, so the split is right;
- on flexible carriers the B-spline, as the more general construction, if its drawbacks are not serious - to be
  explained here (section 4.6);
- `ObjectANCFBeam` may be left out for now; a continuous curve on it would need an extension of the element to a cubic
  interpolation (e.g. with 3 nodes) later;
- the recording of local iterations and the other counters in a general `exu.diagnostics`, with clearer names, as a
  plan step of its own (RG9.17; section 5);
- open: one beam marker per element (or with its neighbours), or one over all elements of the chain that gives a
  sparse view of its coordinates (section 4.5).

## 2. What exists

| item | what it gives | limits |
|---|---|---|
| `MarkerBodyBeamShape` | the 12 or 18 coordinates of one element of `ObjectANCFCable`/`ObjectANCFBeam`, the element length | the joint evaluates the shape functions itself; on `ObjectANCFBeam` the axis is linear in each element, so the tangent jumps between elements |
| `MarkerBodyCable2DShape`, `MarkerBodyCable2DCoordinates` | equidistant points, or the 8 coordinates, of `ObjectANCFCable2D` | 2D, one object type; helpers stored in `angularVelocityLocal` and `jacobianDerivative` of `MarkerData` |
| `ObjectJointSliding` | a point sliding along a chain of elements; the coordinate is algebraic, an increment per step | element switching in `PostNewtonStep` with `UpdateLTGLists`; equal element lengths assumed; the warning at the ends through a non-atomic global flag |
| `ObjectContactCurveCircles` | 2D straight segments in the frame of a rigid marker against circles | see `docs/dev/internals/contactCurveCircles.md` |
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
edited.

### 3.1 What to build on

Marked [v] where the source was checked (bibliographic data or abstract), [k] where it is known but not checked here.

| topic | source | what we take |
|---|---|---|
| curve joints with a frame along a track | Pombo, Ambrosio, Multibody Syst. Dyn. 9 (2003) [v]; Ambrosio, Antunes, Pombo (2015) [v]; Shabana, Zaazaa, Sugiyama, *Railroad Vehicle Dynamics: A Computational Approach*, CRC 2008 [k] | the joint equations on a frame along the curve, the continuity needed, the track built from segments with transitions |
| rotation-minimizing director | Wang, Juettler, Zheng, Liu, ACM TOG 27 (2008) [v]; Bishop (1975) [v] | the double-reflection method for the default director of a rigid curve, with an end twist for closed curves |
| splines and their locality | de Boor, *A Practical Guide to Splines*, Springer 1978 [k]; Farin, *Curves and Surfaces for CAGD*, 5th ed. 2002 [k] | Bernstein form and convex hull (boxes), De Casteljau subdivision, B-splines of local support (section 4.6), the decay of interpolating splines |
| exact screws, SE(3) curves | Mueller, Multibody Syst. Dyn. (2018) [v]; Park, Ravani, ACM TOG 16 (1997) [v]; Sonneville, Cardona, Bruels, CMAME 268 (2014) [k] (the geometrically exact beam of Exudyn) | screw segments by exp of a constant twist; the SE(3) interpolation that a later screw spline and the curve on `ObjectBeamGeometricallyExact` would share |
| arc length in closed form | Farouki, *Pythagorean-Hodograph Curves*, Springer 2008 [k] | an option if a joint needs the arc length exactly; not planned |
| sliding along flexible bodies | Sugiyama, Escalona, Shabana (2003) [v]; Hong, Ren (2011) [v]; Pechstein, Gerstmayr (2013) [v] | the curve parameter as a coordinate of the joint; the switching of elements; ALE for axially moving beams |
| beam-to-beam contact | Wriggers, Zavarise (1997) [v]; Meier, Popp, Wall (2016), Meier, Wall, Popp (2017) [v]; Konyukhov, Schweizerhof (2008) [v]; Litewka (2007) [v] | the closest point, its uniqueness, point and line contact by the angle, the step limit, smoothing over element boundaries |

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
for later, after the polynomial and screw segments are measured. The curve class takes a segment as a type and a block
of coefficients, and the markers and joints see only its evaluation (position, frame and their derivatives by $s$), so a
screw-spline segment is added later as one more type, without a change of the markers and joints; it is meant for rigid
curves, as the deformation of flexible carriers is added in position space (section 4.6).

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

### 4.5 The marker kinds

Three kinds, on one curve class (segments, evaluation, boxes, closest point) - agreed with these names (maintainer
2026-11-22); `ObjectANCFBeam` is left out of the first version (section 4.6):

| marker | carrier | the curve is given | the coordinates of a segment | cost |
|---|---|---|---|---|
| `MarkerRigidCurve` | any rigid marker (`markerNumber`): rigid bodies and nodes, the links of `ObjectKinematicTree`, `MarkerSuperElementRigid` | in the frame of that marker, fixed | those of that marker | lowest: the curve is evaluated once in the marker frame and moved by the frame; screw segments exact |
| `MarkerBeamCurve` (beams and plates) | `ObjectANCFCable`, `ObjectANCFBeam`, later `ObjectBeamGeometricallyExact`, `ObjectANCFThinPlate` | in the local coordinates of the elements: for a beam the axis coordinate and an offset in the cross-section (a rail on the beam), for a plate a curve $(\xi(s), \eta(s))$ on the mid surface (a groove); over a chain of elements, like `slidingMarkerNumbers` | those of the element of the segment and of its neighbours (section 4.6) | the shape functions per evaluation |
| `MarkerSuperElementCurve` | `ObjectFFRFreducedOrder`, `ObjectFFRF`, `ObjectSolidFEM`, `ObjectGenericODE2` | a reference curve (any of the segment types) with sample points embedded in the mesh | the frame and the mesh nodes (or modes) of the samples near the segment | a constant sparse map per sample; on FFRF the modes at the samples, independent of the mesh size |

Beams and plates share the idea of rigid bodies - a curve given in local coordinates of the body - but their position
depends on the shape functions, so they share the marker with each other and not with rigid bodies: the rigid case keeps
its cheap evaluation (one rotation and translation per call) and its exact screw segments. A joint or contact accepts
all three through the same marker interface (position, frame and their derivatives by $s$, Jacobians, the coordinate
subset), as the contact primitives accept any rigid marker.

**The rigid curve sits on a rigid marker** (maintainer 2026-11-22): `MarkerRigidCurve` takes position, orientation,
velocities, Jacobians and the derivative of the Jacobian from the rigid marker `markerNumber` and adds the curve, given
in the frame of that marker; its objects and coordinates are those of that marker. So rigid bodies, rigid nodes, the
links of a kinematic tree and the frame of a superelement need no switches of their own, and the local position and
rotation of the underlying marker are the offset of the curve. Only rigid marker types are accepted underneath, checked
at the assembly; a curve marker on a curve marker is refused. Beams and superelements keep their own markers, as their
curve depends on the deformation.

**One marker per element, or one over the chain (open).** A segment of a C2 curve on a beam depends on several
elements (section 4.6: 3 to 5), so a marker per element alone does not carry the curve.

- *A marker per element*, the joint taking a list (as `ObjectJointSliding` with `slidingMarkerNumbers`): every
  marker is local, but the joint or contact has to collect the neighbours of the active element and build the smooth
  curve itself - the curve code would be in every user again, which section 4.1 avoids.
- *One marker over the chain of elements*, giving a sparse view: the marker holds the curve once (order, continuity,
  boxes) and returns with each evaluation the coordinate subset of the segment at $s$, so the user's LTG list and
  Jacobian contain only these coordinates; the joint changes the subset when $s$ leaves the segment (`PostNewtonStep`
  with `UpdateLTGLists`, as `ObjectJointSliding`; per object, but the sparsity pattern of the system matrix changes and
  the sparse solver analyzes it again). A contact item with many contact points takes the union of their segments, or
  the whole chain with a sparse local Jacobian (as `ObjectContactCurveCircles`). The same form serves the FFRF body (one
  body, the frame and the modes) and the future contact module. What exists: markers on several objects
  (`GetNumberOfObjects`, used by the loads in `CSystem.cpp`) and a fixed coordinate subset (`GetODE2CoordinateSubset`,
  RG22.2.5); new is a subset that depends on $s$.

Decided (maintainer 2026-11-22): one marker over the chain; locality is kept, as long as the users take the subset of
the segment.

**No switch of the segment during the Newton iterations** (maintainer 2026-11-22). A segment that changed with $s$
inside the iterations would change the coordinates and the Jacobian of the equations between two iterations - a
discontinuity that does not converge. So:

- the marker is stateless and never chooses the segment: the user passes the segment index together with $s$, and the
  marker evaluates that segment, also beyond its ends (the polynomial continued, which is smooth; a screw segment
  continued by its twist);
- the active segment is a state of the user, in its data node (for a contact, one per contact point), constant during
  the Newton iterations of a step;
- the user switches it in its `PostNewtonStep`, after the iterations have converged, when $s$ has left the segment by
  more than a small hysteresis: it sets the new segment, asks for `UpdateLTGLists` and returns an error, so that the
  discontinuous iteration repeats the step with the new segment; a jump over more than one segment is allowed and
  reported;
- unlike `ObjectJointSliding`, the switching logic is in one helper of the curve class, used by all users.

The explicit solvers run the same discontinuous iteration after each step, so the switch works there as well; a joint
on a curve is an algebraic constraint, which the explicit solvers refuse unless it can be eliminated.

### 4.6 Continuity on flexible carriers

The reference curve of a rigid body has the continuity it is built with, checked once by the constructor. On a
flexible carrier the deformation is added, and the field of the carrier is only as smooth as its elements:

| carrier | the field | continuity across elements |
|---|---|---|
| `ObjectANCFCable` | cubic Hermite of the nodal positions and slopes | C1 (the curvature jumps) |
| `ObjectANCFBeam` | linear axis with directors | C0 (the tangent jumps) |
| `ObjectSolidFEM` TET4 / TET10 | linear / quadratic displacements | C0 |
| `ObjectFFRFreducedOrder` | modes, computed on such a mesh | C0 between the elements of the mesh |

**Continuity as constraints would stiffen.** Requiring the nodal curvatures of the elements to agree, by equations or
penalties on the body, adds stiffness to the beam or mesh. The marker does not do that: it builds a smooth **curve from
the coordinates**, and the body keeps its equations. The guided point then lies on the smoothed curve, a little off the
element axis, and its constraint force reaches the coordinates of the neighbouring elements as well. Nothing is added to
the stiffness of the body.

**The construction: a displacement B-spline over points of the carrier (the default, maintainer 2026-11-22).** One
construction for all flexible carriers:

- the reference curve is exact (any segment type; on a cable its reference axis);
- the displacements $\mathbf{u}_j$ of points $j$ along the curve are linear in the coordinates: on the cable the nodal
  positions, on meshes and FFRF bodies sample points embedded in the elements (the element shape functions at the
  sample, or the modes at the sample);
- the deformed curve is the reference curve plus a B-spline of control points $\mathbf{c}_j$ formed from these
  displacements: cubic (C2) or quintic (C4), the knots at the reference arc lengths of the points (unequal elements
  are no special case), clamped at the ends of an open curve, periodic for a closed one (a belt);
- the frame: the director is embedded the same way, as a second field, or as the difference to an offset curve.

**The control points.** With the displacements themselves as control points the curve does not pass through the
points: at point $k$ a cubic B-spline gives $(\mathbf{u}_{k-1} + 4 \mathbf{u}_k + \mathbf{u}_{k+1})/6 = \mathbf{u}_k +
h^2 \mathbf{u}_k''/6 + O(h^4)$ - on a circle of radius $R$ the curve lies inside by $h^2/(6R)$, about as far as the
chord of a linear element ($h^2/(8R)$), which throws away the $O(h^4)$ accuracy of the cubic cable. A local
quasi-interpolant removes this: $\mathbf{c}_k = (-\mathbf{u}_{k-1} + 8 \mathbf{u}_k - \mathbf{u}_{k+1})/6$ (equal
spacing; the general form by the knots) reproduces cubic polynomials, so the curve is within $O(h^4)$ of the points
and of a smooth carrier, still local, still linear in the coordinates. The quasi-interpolant is the default; plain control
points are an option where smoothing is wanted (sample points on a mesh at about the element size, which should not
follow the kinks of the element field).

**What it costs, against the quintic correction of the cable.** The alternative for `ObjectANCFCable` keeps the cubic
Hermite curve $\mathbf{r}_e(\xi)$ of each element and adds two quintic terms that vanish with their first derivatives
at both ends, $\tilde{\mathbf{r}}_e = \mathbf{r}_e + L^2 [(\mathbf{c}_k - \mathbf{r}_e''(0)) g_0 + (\mathbf{c}_{k+1} -
\mathbf{r}_e''(1)) g_1]$ with $g_0 = \xi^2 (1 - \xi)^3/2$, $g_1 = \xi^3 (1 - \xi)^2/2$ and $\mathbf{c}_k$ the mean
second derivative at node $k$.

| | quintic correction (cable only) | cubic B-spline, quasi-interpolant | quintic B-spline |
|---|---|---|---|
| continuity | C2 | C2 | C4 |
| through the nodes | exactly, with the nodal slopes | within $O(h^4)$; the tangent at a node is not the nodal slope | within $O(h^4)$ |
| error against the carrier | $\le 0.018\,L^2 \Vert \Delta \mathbf{r}'' \Vert$, only where the curvature jumps | $O(h^4)$ where the deformation is smooth, of the order $h^2 \Vert \Delta \mathbf{r}'' \Vert$ at a jump of the curvature | the same |
| nodes of a segment | 4 (3 elements, 24 coordinates of the cable) | 6 (5 elements, 36 coordinates, 18 of them positions) | about 10 |
| carriers | `ObjectANCFCable` | all: cable, meshes, FFRF, later beams and plates | all |
| boxes | from the Bernstein form of each element | the control points directly (convex hull) | the same |
| code | a special case of one element type | one construction; the ends need the clamped knots | the same, degree 5 |

The cost of an evaluation is small in both (a few basis functions); what grows is the coordinate subset of a segment,
and with it the columns of the joint's Jacobian (36 instead of 24 on the cable for C2). The quintic correction is
kept as an option for the cable if the curve must pass through the nodes exactly; it is not planned.

**`ObjectANCFBeam`** is left out for now (maintainer 2026-11-22): its axis is linear in each element, so a B-spline
over its nodes would lie off the element axis by the sagitta of each element ($h^2/(8R)$), and its frame would come
from interpolated directors. A continuous curve on it needs an extension of the element to a cubic interpolation of the
axis (for example with 3 nodes), later. Evaluated 2026-11-23 (plan steps RG23.5.3 and RG23.12): a third node makes the
axis quadratic, still C0 across elements, and brings the B-spline within $O(h^3)$ of the axis; the decisions before the
work are in the plan. `ObjectBeamGeometricallyExact` needs no third node for a curve: its elements are screws.

The continuity is thus a property of the marker's construction - chosen with it (C1, C2, C3 or C4) - and not of the
carrier.

## 5. Recording the failures of local iterations

Local iterations so far: `RootOfPolynomial` in `CObjectContactConvexRoll` (a one-time warning through a global flag),
`CommonTangentOf2Circles` (a bool or an exception), GJK/EPA (a `converged` flag that triggers a refinement), the ends of
`ObjectJointSliding` (a one-time warning through a non-atomic global flag). With the curve and surface items they become
common.

The curve items report each failure of a local iteration with the item, an event of their own - no convergence,
divergence, the parameter out of the segment, an indefinite Hessian (the closest point not unique), a singular system -
the iterations and the last residual; they continue with the last iterate or the fallback of section 4.3, never with a
silent "no contact". The mechanism is general and is not part of this note: `exu.diagnostics`, plan step RG9.17
(maintainer 2026-11-22), with the local iterations as one of its categories.

## 6. Proposed steps

The note has converged (maintainer 2026-11-22); the proposals are the sub-steps RG23.2 to RG23.11 of the plan.

| proposal | content |
|---|---|
| curve geometry | the curve class in C++ (polynomial segments in Bernstein form, cubic and quintic; screw segments; the director frame; derivatives up to the third; boxes; the closest point by roots and by local Newton) and its Python constructors (C2 cubic and quintic splines through points, from screws, Hermite data, a rotation-minimizing director); tests in `cUtilities` |
| rigid curves | `MarkerRigidCurve` on any rigid marker, with the marker interface for a varying $s$ (position, frame, derivatives by $s$, Jacobians, the coordinate subset of a segment) |
| curve joint | `ObjectJointCurve`: the point and the frame on a curve, the locks, the screw option; tests: a point on a helix (analytic), a body on closed tracks of C1, C2 and C3 (the jumps of the angular velocity and acceleration measured), a guide example |
| beam curves | `MarkerBeamCurve` on `ObjectANCFCable` by the displacement B-spline (quasi-interpolant), plates later, `ObjectANCFBeam` after a cubic extension of the element; tests against `ObjectJointSliding` on the cable, the C2 measured at element boundaries |
| mesh curves | `MarkerSuperElementCurve` on `ObjectFFRFreducedOrder`, `ObjectSolidFEM`, `ObjectGenericODE2` by the same B-spline over sample points, with the constructors in `FEMinterface`; a curve on a bending solid against the analytic deflection |
| tube contact | a tube against spheres and circles, and two tubes (point and line contact); tests: crossing and parallel cylinders, a wire on a cylinder |
| documentation | the theory section of the manual (curves, frames, continuity), examples (a roller coaster, a sleeve on a beam), what remains of RG9.7 (#2980) |
| screw splines | later: a segment type of exact screws with continuous curvature, for rigid curves |
| existing beam markers | evaluated once the curve markers work: `MarkerBodyBeamShape` with the 3D sliding joints (to move to the curve markers), and the 2D cable markers `MarkerBodyCable2DShape`, `MarkerBodyCable2DCoordinates` (whether and how far to adapt them) |

Decided (maintainer 2026-11-21): the frame of the tangent and a director; the screw splines later, as a further segment
type. Decided (maintainer 2026-11-22): the three marker kinds of section 4.5 with their names; the displacement B-spline
on flexible carriers (section 4.6); `ObjectANCFBeam` later; the local iterations recorded by `exu.diagnostics`, plan
step RG9.17 (section 5).

Decided (maintainer 2026-11-22): one beam curve marker over the chain of elements, with the coordinate subset of the
active segment, and no switch of the segment during the Newton iterations (section 4.5).

The beam and mesh markers fit the future contact module (maintainer 2026-11-22): the curve, the coordinate subsets of
the segments and the boxes are readable from the marker, so that the module takes them over without a second
representation.
