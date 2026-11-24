# Curves for beams: a curve builder, and beam elements along a curve

The design of revision2026c step RG23.13.2 (#3681): one way to define a space curve with the orientation of a cross
section, so that the curve can become beam elements, a rigid curve marker or the path of a reeving system. The
decisions are at the end of section 5; the implementation in RG23.13.3 and RG23.13.4.

## 1. The request

Maintainer 2026-11-23:

- `GenerateBeamElementsAlongLine` covers only some beams (RG23.13.1 extends it to all);
- a creator for curves, as `exudyn.shells` has one for plates and shells: space curves in 3D, used for 2D beams
  if they lie in the $x$-$y$ plane, and their orientations (except for beams without a cross section orientation, such
  as `ObjectANCFCable`);
- symbolic functions with derivatives to define curves; concatenated curves with a certain continuity;
- standard cases (straight, circular, helix); curves through points and orientations (or homogeneous
  transformations), interpolated with a selectable continuity;
- several build functions, convertible into beam elements with a discretization and an element template;
- possibly the same curve for the rigid curve markers, and the reeving system later, in 3D as
  `ObjectConnectorReevingSystemSprings` already is;
- what works and what does not, how common FEM codes do it, what is missing.

## 2. What exists

- **`exudyn.curves`** (RG23.2): the curve of the curve markers as a matrix of segments, one row each. Screw segments
  (`LineSegment`, `ArcSegment`, `HelixSegment`, `ScrewSegment`) are exact in position, frame, curvature and torsion;
  polynomial segments (`PolynomialSegment`, `HermiteSegment`, the quintic `TransitionSegment`) carry a position and a
  director in Bernstein form; `SplineCurve` interpolates points with C2 cubic or C4 quintic splines, open or closed,
  with given directors or the rotation-minimizing director (`RotationMinimizingDirectors`). `cUtilities.Curve`
  evaluates position, frame $[\mathbf{t}, \mathbf{n}, \mathbf{b}]$ from tangent and director, curvature and their
  derivatives; `CurveState` gives the end state for chaining. The frame is the frame of a cross section already: the
  tangent and the director made orthogonal to it.
- **The curve markers**: `MarkerRigidCurve` takes this matrix directly; `MarkerBeamCurve` takes it as the reference
  curve of a chain of beams (rollerCoasterFlexible.py builds its track that way, by hand: nodes at equal arc length,
  frames from `Curve.Evaluate`).
- **`exudyn.beams`**: `GenerateBeamElementsAlongLine` (straight lines, all beam types after RG23.13.1);
  `GenerateCircularArcANCFCable2D`; `PointsAndSlopes2ANCFCable2D` (2D, points and slopes); `CreateReevingCurve`
  (2D: circles and their tangent lines, as an ANCF cable or as graphics).
- **`exudyn.shells`**: `ShellMesh` with a `SurfaceMap` $f(x, y)$, called with `exu.symbolic.Real` so that the slopes
  of the nodes follow from its derivatives; maps written with numpy get central differences.

So the geometry layer of curves exists; what is missing is the convenient construction (pieces in a row, symbolic
curves, frames from several sources) and the conversion into elements.

## 3. How FEM and multibody codes do it

- **Abaqus**: beam elements are meshed on wire geometry (lines, arcs, splines of the part); the section orientation is
  a vector $\mathbf{n}_1$ per region ("approximate $n_1$ direction"), projected normal to the tangent; at nodes shared by
  elements of different tangents the normals are averaged unless the node is a kink. Curved reference geometry is
  stress-free.
- **ANSYS**: lines (`L`, `LARC`, `BSPLIN`) meshed with `LESIZE`; the orientation of `BEAM188/189` by an orientation
  keypoint assigned to the lines (`LATT`), or a third node per element; quadratic elements put the middle node on the
  curve.
- **COMSOL, LS-DYNA**: a reference point or a reference direction for the section orientation; LS-DYNA a third
  node per element.
- **Multibody codes** (Simpack SIMBEAM, Adams Machinery, OrcaFlex for lines): beams or rope paths along a curve or a
  sequence of markers; cables and risers start from a static catenary rather than the drawn geometry.

Common to all: the geometry is defined independently of the elements; the orientation is a reference vector (or
point) per curve piece, projected, not a Frenet frame; the mesh is a number of elements or an element size per piece,
with nodes at the ends of the pieces; kinks and branches are separate pieces connected at shared or coupled nodes.

## 4. What works and what does not

**Works directly.**

- Straight, circular and helical pieces as screw segments: exact positions, frames and curvatures, so the nodes of
  any beam can be placed exactly on them; the rigid curve markers take the same rows.
- Curves through points or homogeneous transformations: `SplineCurve` with the directors of the transformations, C2
  (cubic) or C4 (quintic); open or closed.
- Concatenation with continuity: pieces in a row whose end state (`CurveState`) is the start of the next are C1 in
  position and frame by construction; C2 needs equal curvature at the joint, which a quintic `TransitionSegment` between
  two pieces provides (the roller coaster of RG23.4.2 measures the jumps).
- Orientation: the director by a reference vector (an up-vector, projected), by the rotation-minimizing frame (no
  twist rate, the default for cables and pipes), by given frames at points, and an extra twist angle $\theta(s)$
  about the tangent on top of any of them.
- Beams from the curve: nodes at arc-length positions of the curve, their coordinates from the frame there - the
  slope $\mathbf{r}'$ for the cables, the slopes $\mathbf{r}_y$, $\mathbf{r}_z$ of `NodePointSlope23` for `ObjectANCFBeam`,
  the rotation of rigid-body nodes for the geometrically exact beams, the angle for the 2D beams if the curve is in
  the $x$-$y$ plane with the director along $z$.
- Stress-free reference: the geometrically exact beams take the relative motion of their nodes as reference (stress-free
  by construction); `ObjectANCFBeam` is stress-free with `strainIsRelativeToReference` (RG23.5.3.3); the ANCF cables are
  stress-free in their reference slopes.

**Works with approximation.**

- Symbolic curves $\mathbf{r}(t)$ with `exu.symbolic.Real`: the derivatives are exact, but the parameter $t$ is not
  the arc length and the C++ curve takes only polynomial and screw rows. The builder samples $\mathbf{r}(t)$, computes
  the arc length by Gauss integration of $|\mathbf{r}'(t)|$, places points at equal arc length with $\mathbf{r}$ and
  $\mathbf{r}'$ exact, and makes a Hermite (quintic, with $\mathbf{r}''$) spline of them; the deviation at the middle of
  each segment is reported, and the number of segments chosen for a tolerance. The beam nodes can take the exact
  values directly, so only the curve markers see the approximation.
- The element axis between the nodes follows its own interpolation, not the curve: a chord-like cubic for the ANCF
  cable (exact slopes at the nodes), the screw of the geometrically exact element, linear or quadratic for
  `ObjectANCFBeam`. The error is that of the discretization; an element size from a curvature tolerance
  ($h \approx \sqrt{8\,\delta/\kappa}$ for a sagitta $\delta$) makes it explicit.

**Does not work (or not in one curve).**

- Kinks (C0 joints): one node has one frame; a kink is two chains joined rigidly at a corner (a `GenericJoint` or
  shared position with a rigid link), which the builder can create but not as one beam chain.
- Branches and networks (T-joints, frames of trusses): a set of curves with coupled end nodes, not a curve.
- Frenet frames as orientation: undefined on straight parts and flipping at inflection points; offered only implicitly
  by the screw pieces (helix, arc), where they coincide with the frame of the screw.
- Arbitrary functions inside the C++ curve markers: the segment rows are polynomials and screws; a symbolic curve
  reaches them only as the spline of section 4.
- 3D reeving geometry in closed form: the common tangent of two sheaves in different planes needs a small Newton
  iteration per span (two angles); coplanar sheaves have the closed form of `CreateReevingCurve`.

## 5. Proposal

**A builder in `exudyn.curves`** (geometry only, no items):

```python
c = curves.CurveBuilder(position=[0, 0, 0], rotationMatrix=np.eye(3), continuity=2)
c.Line(2.)                                   #a straight piece of length 2 along the current tangent
c.Arc(radius=1., angle=np.pi/2, bank=0.)     #an arc to the side given by bank about the tangent (0: towards the normal)
c.Helix(radius=0.5, pitch=0.2, turns=3)
c.Twist(np.pi/4, length=1.)                  #rotate the director about the tangent along a piece
c.Points(points, frames=None)                #a spline through points (C2 or C4 from continuity), with frames or the current director
c.Function(r, t0, t1, director=None, tolerance=1e-5)   #r(t) with exu.symbolic.Real; approximated by a quintic spline
c.Close()                                    #a transition back to the start, for closed curves
segments = c.Segments()                      #the matrix for MarkerRigidCurve, MarkerBeamCurve and cUtilities.Curve
```

Each piece starts with the end state of the previous one (`CurveState`); with `continuity=2` a quintic transition is
inserted where the curvature jumps (between a line and an arc), with a given transition length; `continuity=1` keeps
the jump. Standard curves as class methods: `CurveBuilder.Straight`, `.Circle`, `.Helix`, `.FromPoints`,
`.FromTransformations` (homogeneous transformations, their rotation the frame), `.FromFunction`. The orientation
mode: `director='rotationMinimizing'` (default), an up-vector, or given frames; a twist function on top.

**The elements in `exudyn.beams`**:

```python
beamData = beams.GenerateBeamElementsAlongCurve(mbs, segments, beamTemplate, numberOfElements=None, elementLength=None,
                                                nodesAtJoints=True, closed=False, nodeType=exu.NodeType.RotationEulerParameters,
                                                gravity=[0, 0, 0], groundConstraintsStart=None, groundConstraintsEnd=None)
```

with the dict of `GenerateBeamElementsAlongLine` plus `'curveParameters'` (the $s$ of the nodes), and the curve
marker on the chain on request (`MarkerBeamCurve` with the segments as reference curve, as in rollerCoasterFlexible.py).
`GenerateBeamElementsAlongLine` becomes a special case (a curve of one `LineSegment`), its results unchanged.

**Decisions before the work** (proposals marked):

- B1: the builder in `exudyn.curves`, the elements in `exudyn.beams`, the builder independent of items (proposed); or
  one class that builds both, as `ShellMesh` does.
- B2: the curve stays the segment matrix of RG23.2; symbolic curves enter as quintic splines with a reported tolerance,
  the beam nodes taking the exact values (proposed); or a symbolic curve type in C++ (large, and only for rigid curves).
- B3: orientation by the rotation-minimizing director, an up-vector or given frames, plus a twist function (proposed);
  no Frenet mode.
- B4: the discretization by a number of elements or an element length per piece, nodes at the joints of the pieces by
  default, closed curves as closed chains (proposed); an element length from a curvature tolerance as an option later.
- B5: kinks and networks not in the builder now; two chains and a joint by hand (proposed).
- B6: 3D reeving later, as a builder piece `Sheaves(...)` (circles with center, axis, radius and the side of the
  wrap, the spans by a Newton iteration on the two tangent points), giving the segments for an ANCF cable and the
  circle list of `ObjectConnectorReevingSystemSprings` (proposed: after B1-B4 work).

Decided (maintainer 2026-11-24): B1, B2 as proposed; B3 as proposed, with a simple way to design curves that need no
twist (the rotation-minimizing director as default); B4 as proposed, for now with one `globalElementMaxLength`
(None by default, so that other options can follow), nodes at the joints by default; B5 as proposed; B6 later, without
a step or an issue now.

## 6. Steps (RG23.13.3, RG23.13.4)

1. `CurveBuilder` with Line, Arc, Helix, Twist, Points, Close and the transitions; tests against the exact screws and
   the measured jumps.
2. `Function`: symbolic curves, arc length, the spline and its tolerance.
3. `GenerateBeamElementsAlongCurve` for all beam types; tests: a circular ring stress-free under no load for each
   type, a helix spring against its spring constant, the roller coaster track built by it.
4. Reeving pieces in 3D (B6).
