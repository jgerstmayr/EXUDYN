# Markers for 3D surfaces

The evaluation of revision2026c step RG24.1: surfaces on bodies - first the interfaces of reduced bodies between the
too stiff RBE2 and the too soft RBE3, then the surfaces for contact. The curves are in `curveMarkers.md` (RG23), whose
pattern - a marker that provides the geometry, users that do not see what carries it, a segment as a state of the user,
the recording of local iterations - this note takes over for surfaces. Revised 2026-11-24 with the use cases of the
maintainer; the first version (2026-11-21) proposed one polynomial interface marker for everything. The questions of
section 6 decided by the maintainer 2026-11-25.

## 1. The use cases (maintainer 2026-11-24)

**(A) Interfaces between `ObjectFFRFreducedOrder` bodies.** Today RBE2 or RBE3 static modes (`HCBstaticModeSelection`
of `FEMinterface.ComputeHurtyCraigBamptonModes`): RBE2 is too stiff, RBE3 too soft. A polynomial enhancement is
valuable and works in many cases with a few deformation modes attached to the interface: the in-plane deformation (3
modes: two stretches and the shear), the out-of-plane deformation (warping). The case in view: two beam-like structures
with open cross-sections connected, which includes warping. The enhancement acts first in the computation of the modes
in the FEM module, as an extension of RBE3 (`FlexibleIE`, section 4.1); then a marker on the superelement
(`MarkerSuperElement...`, section 4.2) gives these deformation coordinates to a connector, possibly of higher order.

**(B) Contact of surfaces** of `ObjectFFRFreducedOrder`, `ObjectANCFThinPlate`, `ObjectSolidFEM` and rigid bodies -
the interface of the surface always the same, deformable or rigid. Patches rectangular (triangular possibly), flat in
the reference configuration, arbitrarily curved, or of a special shape - cylindrical, elliptical, spherical, where an
exact reference geometry is an advantage (a cylinder that stays a cylinder). Applications: body-body contact (gears,
joints, impact), press fits, bolted joints. For sliding contact, G1-continuous Gregory patches are the candidates; for
the other contacts the compatibility with the underlying elements counts (e.g. the cubic plate element).

**(C) Contact of a surface with a sphere, a cylinder, a curve** (later further primitives).

**(D) The contact module.** The single contact items are developed first, as for the curves and the primitives; what
handles large numbers of contacts goes into the future contact module (`futureContactModule.md`). The single items make
the basic functionality testable, so that the module is easier to build.

**Answers to the questions of the first version:** RBE2 or RBE3 is chosen today by the modes computed in the FEM
module, not by a marker or connector. One polynomial field per interface - probably yes; but Gregory patches should
be possible already, and somehow connectable.

## 2. The principle: the marker provides the surface

As rigid-body nodes and rigid markers fit every place where a frame is needed - a rigid body, the node of a beam, a
superelement - without duplicating anything, a **surface marker** provides the surface, and the connectors and contacts
work on any surface marker, without distinguishing what is behind it (a rigid body, `ObjectFFRFreducedOrder`,
`ObjectANCFThinPlate`, `ObjectSolidFEM`). The curve markers are the model: `Marker::Curve` and
`ComputeCurveData(segment, s)` give position, frame, derivatives and Jacobians; `Marker::Surface` and
`ComputeSurfaceData(patch, u, v)` give

- the position $\mathbf{r}(u, v)$, the tangents $\mathbf{r}_u$, $\mathbf{r}_v$, the second derivatives, the normal;
- the velocity at $(u, v)$;
- the Jacobians of the position, of the tangents and of the normal by the coordinates of the patch.

The patch is a state of the user, kept in its data node with $(u, v)$, and switched after a step - as the segment of a
curve. A patch depends on a few coordinates (the nodes around it), which the user takes as its coordinates.

Two capabilities are kept apart, because they serve different users:

| capability | what it gives | users |
|---|---|---|
| **interface** (A) | the pose of the interface plus its deformation coordinates $\mathbf{a}$ (the rigid motion and the polynomial modes), with Jacobians | connectors that tie two interfaces, loads |
| **surface** (B, C) | the geometry $\mathbf{r}(u, v)$ of the patches, with derivatives and Jacobians | contacts |

A polynomial interface also gives a surface (its reference surface plus the polynomial field), so one marker may have
both; a Gregory patch network has only the surface.

## 3. What exists

- `MarkerSuperElementRigid` (RBE3-like weighted mean and rotation, `rotationMode` `Alternative` or `BestFit`,
  internals/superElements.md), `MarkerSuperElementPosition`. RBE2 and RBE3 as static modes of
  `ComputeHurtyCraigBamptonModes` (`HCBstaticModeSelection.RBE2`, `.RBE3`, with `RBE3secondMomentOfAreaWeighting`): 6
  static modes per interface, of a rigid motion of the interface (RBE2) or of its averaged rigid motion (RBE3).
- The surface functions of `FEM.py`: `GetSurfaceTriangles`, `GetSurfaceTriangles6` (TET10), `VolumeToSurfaceElements`,
  `GetNodeWeightsFromSurfaceAreas`, node selectors on cylinders, circles, lines, boxes.
- The curve markers and their users (RG23): `EGeometry::Curve`, segments, closest points by local Newton, boxes.
- `ObjectANCFThinPlate`: the cubic plate element, whose shape functions give its surface within an element.

## 4. The concept

### 4.1 (A) Polynomial interface modes in the FEM module

The interface nodes $i$ get coordinates $(u_i, v_i)$ on the plane (or the reference surface) of the interface, fitted in
Python. Besides the 6 rigid motions, a set of **polynomial interface fields** $\boldsymbol{\Phi}_k(u, v)$ - each a
displacement field of the interface nodes:

- in-plane: the stretches $u$ along $u$, $v$ along $v$ and the shear (3 fields, degree 1);
- out-of-plane: the warping $w = u v$ and the bending of the cross-section $w = u^2$, $v^2$ (degree 2);
- higher degrees by the tensor product of Legendre polynomials, the rigid motions removed.

Two ways to make modes of them, as RBE2 and RBE3 differ - RBE means rigid body element, so the extensions are
**interface elements** (IE):

1. **`FlexibleIE`** (distributed, RBE3-like): the averaged motion of each field by a weighted least-squares
   projection, the interface otherwise free; a mode per field from the load that the projection distributes. With no
   fields it is RBE3.
2. **`PolynomialIE`** (constrained, RBE2-like on the enlarged space): the interface nodes follow exactly the rigid
   motions plus the polynomial fields; a static mode per field. Stiffer than `FlexibleIE`, as soft as the fields allow;
   with no fields it is RBE2.

`FlexibleIE` comes first: it induces less locking, and it extends the RBE3 modes of `ComputeHurtyCraigBamptonModes`
by the fields, the same weighted projection; `PolynomialIE` follows on the code of the RBE2 modes (maintainer
2026-11-25). Both are values of `HCBstaticModeSelection`, with `interfaceFields` = a list of the fields ('stretch',
'shear', 'warping', 'bending' or a degree).

Done (RG24.2, #3732): `FEMinterface.GetInterface(nodeList, weights, fields)` and `interfaceFields` of
`ComputeHurtyCraigBamptonModes`; the fields are orthonormal to the rigid motions in the inner product weighted by the
node weights, so their amplitudes are the projections. On a C profile (Tet10, clamped, end moment, cut at L/2 into two
reduced bodies tied by their amplitudes) the twist over the one body: RBE2 0.584, RBE3 1.045, `FlexibleIE` degree 2
1.019, degree 3 1.004, degree 4 1.002; `PolynomialIE` degree 2 0.734. `'warping'` ($w = u v$ in the principal axes)
is the warping of a doubly symmetric section; the C profile, whose warping refers to its shear center, needs the
degree 2 or more (`'warping'` alone 1.045).

The modes then carry the interface deformation; `ObjectFFRFreducedOrder` needs nothing new. The interface coordinates
$\mathbf{a}$ (rigid pose plus the amplitudes of the fields) are the weighted least-squares fit of the nodal
displacements, a constant projector $\mathbf{P}$ applied to the modes, precomputed like `precomputeMarkerModes`.

### 4.2 (A) The interface marker and the tie

`MarkerSuperElementInterface`: on `ObjectFFRFreducedOrder` (later `ObjectSolidFEM`,
`ObjectGenericODE2`), the pose of `MarkerSuperElementRigid` plus the vector $\mathbf{a}$ of the field amplitudes in the
co-rotated frame, with Jacobians. `ObjectConnectorInterfaceSpringDamper` (the tie of this section, renamed in 7.7): equal poses (6 equations) and equal
field amplitudes of the fields the two interfaces share (or a penalty on their difference); the two interfaces must
have the same fields on the same parametrization, which the constructor in Python checks. A beam node on the pose with
the fields free is RBE3-like, with the fields zero RBE2-like.

The test of the use case: two beam-like FFRF bodies with an open cross-section (a C or an I profile) under torsion,
tied, against the one-body FE solution - RBE2, RBE3, `FlexibleIE` and `PolynomialIE` with and without warping.

Done (RG24.3, #3733) on ObjectFFRFreducedOrder: the marker composes a `MarkerSuperElementRigid` for its pose and
gives $\av = \Am\qv_m$ as its coordinates; the tie is a penalty (a connector, not a constraint) on the relative
displacement, the rotation vector of the relative rotation and the difference of the amplitudes, with a numerical
Jacobian. The C profile (Tet10, clamped, end moment, cut at L/2, FlexibleIE degree 3, 8 eigenmodes per body): the
twist over the nonlinear `ObjectSolidFEM` 1.0000 (one reduced body) and 1.0045 (two tied) in the linear range, 1.0013 and
1.0058 at 0.31 rad; RBE3 tied 1.045; after a moment step the tied bodies follow the one body to 6.7 percent of the
largest twist, RBE3 36 percent. On ObjectSolidFEM (RG24.3.1, #3734): the amplitudes relative to the best-fit rigid
motion (rotationMode BestFit), the Jacobian $w_i \Phi^{(i)T}\Rot\tp$ without the derivative of $\Rot$; the reduced half
tied to the solid half twists 1.0045 (linear range) and 1.0049 (0.31 rad) over the one-body solid - the third variant
of FEMredesign.md section 7.4.

The interface needs no patches: the fields are functions of the coordinates $(u, v)$ of the interface nodes, so the
shape of the cross-section only enters through the nodes and their weights; a tied interface interpolates the
deformation, not the geometry. The patches of section 4.3 are for the surfaces.

### 4.3 (B) The surface: patches with a reference geometry and a deformation

A surface marker holds **patches**, each on a rectangle $(u, v) \in [0, 1]^2$; triangles come with the contacts on
meshes that need them (RG24.6, RG24.7) - press fits, a contact with `ObjectANCFThinPlate` or gear teeth work with
rectangles. A patch is a reference
geometry plus a deformation linear in the coordinates:

$$
\mathbf{r}(u, v) = \mathbf{S}(u, v) + \sum_e W_e(u, v)\, \mathbf{d}_e ,
$$

with the reference $\mathbf{S}$ - a polynomial (Bezier) patch, or an exact analytic patch: a part of a plane, a cylinder,
a sphere, an ellipsoid, so that a cylinder stays a cylinder - and the displacements $\mathbf{d}_e$ of the nodes (or the
modes) around the patch, weighted by $W_e$ - the shape functions of the patch type. This is the pattern of the curve
markers with a reference curve plus the B-spline of the displacements.

| patch type | continuity | carriers | for |
|---|---|---|---|
| analytic (plane, cylinder, sphere, ellipsoid part) + polynomial deformation | inside the patch C-infinity | rigid bodies, polynomial interfaces | bearings, press fits, pins, balls |
| the element shape (cubic plate, the faces of TET4/TET10) | C1 (plate) or C0 (tetrahedra) at the element edges | `ObjectANCFThinPlate`, `ObjectSolidFEM`, FFRF meshes | compatibility with the elements: press fits, bolted joints |
| Gregory patches over the surface nodes | G1 everywhere, also at irregular vertices | meshes of `ObjectSolidFEM`, `ObjectFFRFreducedOrder` | sliding contact: gears, joints |
| bicubic B-spline on a structured grid | C2 | extrusions, surfaces of revolution | later |

Gregory patches over a mesh are "connected" by construction: the network shares the edge curves and the tangents along
them, built from the nodal positions and normals of the mesh; each patch depends on the nodes of its face and its
neighbours. A patch of the rigid surface is the same patch with no coordinates. So one interface - `ComputeSurfaceData`
- serves the rigid, the FFRF, the plate and the solid surfaces.

### 4.4 (B, C) The contacts on surface markers

As the tube contacts on curve markers, each a single item first, with the contact law of the primitives
(`ContactPrimitiveForce.h`, friction, user function), the closest point by a local Newton iteration in $(u, v)$ started
from the previous step, the patch switched after a step, the boxes from the control points:

1. `ObjectContactSphereSurface`: a sphere against a surface marker - the simplest, the test of every surface.
2. `ObjectContactCurveSurface`: a tube (a curve marker with a radius) against a surface - covers a cylinder as a
   straight tube.
3. `ObjectContactSurfaceSurface`: the points of a grid of one surface (Gauss points of its patches) against the other,
   a penalty per point - press fits, bolted joints, impacts of plates; the mortar version later.

What handles many patches and many pairs - the broad phase, the parallel loop - goes to the contact module.

## 5. The development, simple first without losing generality

| step | content |
|---|---|
| RG24.2 | (A) the interface modes in `FEMinterface`: `FlexibleIE` with the fields, then `PolynomialIE`; their test on two beam-like FFRF bodies with open cross-sections against the one-body solution |
| RG24.3 | (A) the interface marker with the field amplitudes and the tie connector; the manual section on interfaces (RBE2, RBE3, polynomial) |
| RG24.4 | (B) the surface geometry in C++ (`EGeometry::Surface`): patches of the analytic types and Bezier, derivatives to the second order, normals, boxes, the closest point; in `cUtilities`, tested |
| RG24.5 | (B) `Marker::Surface` with `ComputeSurfaceData`; `MarkerRigidSurface` (patches on a rigid marker) and `ObjectContactSphereSurface`; tests: a ball on a plane, in a cylinder, on a sphere (analytic) |
| RG24.6 | (B) the element shape as surface: `ObjectANCFThinPlate` and the faces of `ObjectSolidFEM`; a ball on a plate against the plate as rigid |
| RG24.7 | (B) Gregory patches over the surface nodes of a mesh; a ball sliding over a curved mesh, smooth against the faces |
| RG24.8 | (C) the curve and the surface-surface contact, single items |

## 6. Decisions (maintainer 2026-11-25)

1. The names: `FlexibleIE` (flexible interface element) for the RBE3 extension, `PolynomialIE` for the RBE2 extension;
   not RBE..., which means rigid body element.
2. `FlexibleIE` first, as it induces less locking; `PolynomialIE` after it, as far as the simpler way allows.
3. The interface marker and the surface marker are two markers.
4. Rectangular patches first; the triangles later for the contacts where rectangles do not work.
5. The interface steps (A) first, RG24.2 and RG24.3, before the 1.14 release; the surface steps (B) after them, in
   the order that fits.
6. The names (maintainer 2026-11-25): Marker + carrier + what it provides, as for the curve markers.
   - Interface markers (pose and field amplitudes, for ties): `MarkerSuperElementInterface` on the mesh-based bodies
     (ObjectFFRFreducedOrder first, ObjectSolidFEM and ObjectGenericODE2 later); a `MarkerBeamInterface` only if a beam
     with a deformable cross-section comes. A rigid body needs none: `ObjectConnectorInterfaceTie` takes a rigid marker
     as the side with zero amplitudes.
   - Surface markers (geometry for contact): `MarkerRigidSurface` (analytic and Bezier patches, RG24.5),
     `MarkerSuperElementSurface` (the mesh faces, Gregory patches, RG24.6/RG24.7), `MarkerPlateSurface`
     (ObjectANCFThinPlate, RG24.6). Rectangle or triangle is a patch type of a surface marker, not a marker of its own.
   - The tie: `ObjectConnectorInterfaceTie`.

## 7. The interface connector and the interface joint: proposals (2026-11-26)

The maintainer's points on `ObjectConnectorInterfaceTie` (2026-11-26): it is a spring-damper, so *tie* is the wrong
word; its parameters are ad hoc (one `stiffness`, one `rotationalStiffness`, one `fieldStiffness`) instead of the
couplings of `ObjectConnectorRigidBodySpringDamper`; the fields need integrals over the interface, not a penalty on
amplitudes; it needs a user function with access to the rigid motion and the deformation of the interface, for
nonlinear laws, contact and friction; and the constraint that joins two interfaces rigidly is missing. With the moving
frames of `ObjectFFRFreducedOrder`, both items are geometrically nonlinear in the rigid motion and model moderately
large deformations.

### 7.1 What the two sides provide

Each side $s = 0, 1$ is a `MarkerSuperElementInterface` (or a rigid marker, with no fields): the pose $\mathbf{p}_s$,
$\mathbf{R}_s$ of the interface frame and the amplitudes $\mathbf{a}_s$ of the fields $\boldsymbol{\Phi}_s(u, v)$, which are
polynomials in the coordinates $(u, v)$ of the interface plane (`GetInterface`: the axes are the in-plane principal
axes and the normal, $u$ and $v$ scaled by the radius of gyration). A point $(u, v)$ of the interface is therefore
known everywhere, not only at the nodes:
$$
\mathbf{x}_s(u, v) = \mathbf{p}_s + \mathbf{R}_s \left( \mathbf{X}(u, v) + \boldsymbol{\Phi}_s(u, v)\, \mathbf{a}_s \right),
\qquad \mathbf{X}(u, v) = r_g\, (u\, \mathbf{e}_1 + v\, \mathbf{e}_2),
$$
with the velocity from $\dot{\mathbf{p}}_s$, $\boldsymbol{\omega}_s$ and $\dot{\mathbf{a}}_s$, and the Jacobians
$\partial \mathbf{x}_s / \partial \mathbf{q}$ from those the marker has (position, rotation, amplitudes). The fields
must be evaluable at any $(u, v)$: today the marker holds them at its nodes only; the coefficients of the polynomials
are added to the marker (`interfaceFieldCoefficients`, from `GetInterface`), or the fields at given points.

### 7.2 Names

In finite element codes a *tie* is a kinematic constraint (Abaqus `*TIE`), so the name belongs to the constraint, if to
anything. In Exudyn a *joint* is a constraint and a *connector* a spring-damper (`ObjectJointGeneric`,
`ObjectConnectorRigidBodySpringDamper`). Proposals:

| item | recommended | alternatives |
|---|---|---|
| the spring-damper (today's tie) | `ObjectConnectorInterfaceSpringDamper` | `ObjectConnectorInterfaceLayer` (a distributed elastic layer), `ObjectConnectorInterfaceCohesive` |
| the constraint | `ObjectJointInterface` | `ObjectJointInterfaceTie`, `ObjectConstraintInterface` |

The tie was added after the release 1.13.6 and is not released: it is renamed without deprecation.

### 7.3 The spring-damper: three ways to the forces

**Option A - resultants, as ObjectConnectorRigidBodySpringDamper.** The relative pose in the frame of side 0 (the
displacement and the rotation vector) with a $6 \times 6$ stiffness and damping matrix, the couplings included; the
amplitudes with an $n_a \times n_a$ matrix (or a vector, diagonal); a user function of the relative pose, its velocity,
the amplitudes and their rates, returning the $6 + n_a$ forces. Cheap and close to what exists; but the field
stiffness has no physical meaning (a penalty), and contact or friction on the interface cannot be written with
resultants.

**Option B - integration over the interface (recommended).** The connector is a distributed layer: at integration
points $(u_i, v_i)$ with weights $w_i$ (areas), the relative displacement
$\Delta \mathbf{u}_i = \mathbf{R}_0^{\mathrm{T}} (\mathbf{x}_1(u_i, v_i) - \mathbf{x}_0(u_i, v_i))$ and its velocity in the
frame of side 0, split into the normal component and the two tangential ones; the traction
$\mathbf{t}_i = \mathrm{diag}(k_n, k_t, k_t)\, \Delta \mathbf{u}_i + \mathrm{diag}(d_n, d_t, d_t)\, \Delta \dot{\mathbf{u}}_i$
(stiffness per area, N/m$^3$), and the generalized forces from the virtual work
$\delta W = -\sum_i w_i\, \mathbf{t}_i \cdot \delta \Delta \mathbf{u}_i$. Three components of stiffness and damping, normal
and transverse, as the maintainer suggests; the resultant stiffness of Option A follows from the moments of the
weights ($k_n A$, $k_t A$, $k_t I_p$ in torsion, $k_n I_y$, $k_n I_z$ in bending, and $\sum w_i \boldsymbol{\Phi}_i^{\mathrm{T}}
\mathbf{K} \boldsymbol{\Phi}_i$ for the fields), so Option A is the special case of a linear law, and the fields are coupled
to the rigid motion as the geometry says. A user function per point,
`tractionUserFunction(mbs, t, itemNumber, pointIndex, u, v, deltaU, deltaU_t)` returning the local traction (3), writes
nonlinear laws, a gap that opens (no tension in the normal direction), cohesive damage, regularized friction.
The integration points, three options:

- **B1 (recommended default): the interface nodes and their weights**, which the markers have: no geometry to give,
  the same quadrature as the interface modes, and consistent with them; for nodes of the two sides that do not
  coincide, the points of side 0 and the fields of side 1 evaluated there (7.1).
- **B2: points and weights given by the user**, in $(u, v)$: any quadrature, also on a part of the interface (a
  contact zone, a bolt flange).
- **B3: a simplified cross-section geometry** - a `BeamSectionGeometry` (rectangle, circle, tube, polygon) with Gauss
  points, made in Python by a helper (`exudyn.FEM.InterfaceQuadrature(sectionGeometry, order)`) that returns the
  points and weights of B2; the C++ item needs no geometry of its own.

Cost: per point $3 \times (6 + n_a)$ per side for the Jacobian; for 50 points and $n_a = 9$ about 4500 products per
evaluation - small against the reduced bodies. The Jacobian analytic for the linear law (it is the $\sum w_i
\mathbf{J}_i^{\mathrm{T}} \mathbf{K} \mathbf{J}_i$ of the point Jacobians, plus the geometric term of the rotations, numerically at
first), numerical with a user function.

**Option C - both:** Option A as the resultant item for rigid-rigid and rigid-flexible cases, Option B for the
distributed layer. Not recommended: the rigid-rigid case is `ObjectConnectorRigidBodySpringDamper` already, and B with a
linear law contains A.

### 7.4 The joint

`ObjectJointInterface`: the algebraic equations
$$
\mathbf{R}_0^{\mathrm{T}}(\mathbf{p}_1 - \mathbf{p}_0) = \mathbf{0}, \qquad \mathrm{Log}(\mathbf{R}_0^{\mathrm{T}}\mathbf{R}_1) = \mathbf{0}, \qquad
\mathbf{a}_1 - \mathbf{a}_0 = \mathbf{0},
$$
$6 + n_a$ Lagrange multipliers, index 3 as the other joints (an index-2 option later); the Jacobians are those the tie
uses already. With a rigid marker on one side, $\mathbf{a}_0 = \mathbf{0}$: the flexible interface held rigid in the
deformation of its fields (RBE2-like up to the fields). The multipliers are the resultant force, torque and the
generalized forces of the fields - output variables `ForceLocal`, `TorqueLocal`, `Coordinates`. Equal amplitudes are
the weak (mortar-like) equality of the displacements of the two interfaces in the space of the fields, not a
constraint per point, which would overconstrain the reduced bodies. A constraint per integration point (B1/B2) is not
proposed.

### 7.5 Questions for the maintainer

1. The names: `ObjectConnectorInterfaceSpringDamper` and `ObjectJointInterface` (recommended), or others of 7.2?
2. Option B (the distributed layer) as the spring-damper, with the default B1 (the nodes and weights of the
   markers) and B2/B3 as options - or Option A (resultants) first, B later?
3. The law of Option B: linear normal and tangential stiffness and damping plus the per-point user function
   (recommended), or also a resultant user function on the relative pose and amplitudes?
4. Friction and a gap need a state per point (stick, the last tangential slip): as data coordinates of the item, with
   the post-Newton switching of the contact objects - now, or after the plain law?
5. The fields evaluated anywhere (7.1): the polynomial coefficients in the marker (recommended), or the fields given
   at the integration points?
6. The joint in 1.14, or after it with the spring-damper of Option B?

### 7.6 Steps, once decided

- rename (7.2) and the coefficients of the fields in `MarkerSuperElementInterface` (7.1);
- `ObjectJointInterface` (7.4), tested on the C profile against the spring-damper with large stiffness and the one body;
- Option B with B1, the linear law and the user function; B2, and the helper of B3; tested on the C profile (the
  twist of the layer against the resultant formula), and a bolted flange with a gap that opens;
- friction and the gap state (question 4), if decided.

### 7.7 Decisions (maintainer 2026-11-26)

As recommended: the names `ObjectConnectorInterfaceSpringDamper` and `ObjectJointInterface` (7.2); the spring-damper
as the distributed layer of Option B, with the interface nodes and weights (B1) as the default, points and weights of
the user (B2) and the quadrature helper of a section (B3) as options; the linear normal and tangential law plus the
per-point user function; the fields evaluated anywhere through their polynomial coefficients in the marker (7.1). The
joint comes before 1.14. Friction and the gap state per point (question 4) are not planned before 1.14. The steps
RG24.3.2-RG24.3.5.
