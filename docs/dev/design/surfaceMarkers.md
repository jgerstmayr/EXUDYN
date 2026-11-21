# Markers for 3D surfaces

The evaluation of revision2026c step RG24.1: surfaces of higher-order interpolation on bodies - first as an extension
of the RBE2/RBE3 interfaces of meshes (an interface with a rigid motion and a polynomial deformation), then as surfaces
for contact. It continues RG9.7 (#2980) for surfaces; the curves are in `curveMarkers.md` (RG23), whose concept of a
reference geometry plus a field linear in the coordinates, and whose recording of local iterations (section 5 there),
this note takes over.

## 1. The request

Maintainer 2026-11-21, for 1.14:

- extend the RBE2/RBE3 idea - rigid interfaces and interfaces of averaged deformation - to surfaces with a higher-order
  interpolation, of the geometry and of the deformation; more accurate than RBE3, for example where a beam-like
  structure is connected; also for contact with the surfaces of `ObjectFFRFreducedOrder` and between meshes;
- the reference geometry also on a cylinder or an ellipsoid (or a generalization), with a polynomial deformation on it;
- the tied connection of two such surfaces (an extended RBE3), and contact;
- which interpolation fits (cubic or higher; patches with continuous tangents, ideally continuous curvatures, would
  improve contact much, unlike thin plates with their discontinuities at the boundaries);
- in 1.14 at least the RBE2/RBE3 extension, and a good starting point for contact.

## 2. What exists

- `MarkerSuperElementRigid` (RBE3-like: the weighted mean position and a rotation of the node set, `rotationMode`
  `Alternative` or `BestFit`, design `markerSuperElementRigid.md`, RG22.2), `MarkerSuperElementPosition` (the weighted
  mean). RBE2 appears only as a choice of static modes in `ComputeHurtyCraigBamptonModes` (`HCBstaticModeSelection`).
- The surface functions of `FEM.py`: `GetSurfaceTriangles`, `GetSurfaceTriangles6` (the 6-node faces of TET10),
  `GetNodeWeightsFromSurfaceAreas`, the node selectors on cylinders, circles, lines and boxes.
- No surface marker with interpolated geometry; the pressure faces of `ObjectSolidFEM` are object parameters. When the
  pressure faces were decided (maintainer 2026-11-17, RG22), the name `MarkerBodySurface` was not taken because "a
  MarkerSuperElementSurface would mean something else" - this.
- `futureContactModule.md` section 3 lists FEM surfaces (triangles moving with the nodes) as shapes of the module.

## 3. Literature

- **RBE2, RBE3.** RBE3 (Nastran; *distributing coupling* in Abaqus): the reference node moves with the weighted average
  of the nodes, distributes loads without adding stiffness; its rotation is a least-squares fit, not rigid. RBE2
  (*kinematic coupling*): the nodes follow the rigid motion - it stiffens the interface. Both carry no deformation of the
  interface itself.
- **Interface reduction.** Craig, Chang (1977), and Krattiger et al., *Interface reduction for Hurty/Craig-Bampton
  substructured models: review and improvements*, MSSP (2019): the interface motion reduced to a few shapes; arXiv
  2501.14586 (2025): an interface reduction on an orthogonal polynomial series - the closest match to the polynomial
  interface proposed here.
- **Tying of non-matching meshes.** Puso, *A 3D mortar method for solid mechanics*, IJNME 59 (2004),
  doi:10.1002/nme.865; Puso, Laursen, mesh tying on curved interfaces (2003).
- **Smooth contact surfaces.** Puso, Laursen, *A 3D contact smoothing method using Gregory patches*, IJNME 54 (2002),
  doi:10.1002/nme.466: Gregory patches interpolate the nodes with G1 continuity on regular and irregular meshes;
  Krstulovic-Opara, Wriggers, Korelc (2002): quartic Bezier surfaces, only quasi-C1 across edge nodes; Stadler,
  Holzapfel, Korelc (2003): NURBS; De Lorenzis, Wriggers, Hughes, *Isogeometric contact: a review*, GAMM-Mitt. 37
  (2014); Temizer, Wriggers, Hughes, CMAME 200 (2011). Loop, Schaefer, Ni, Castano, ACM TOG 28 (2009): Gregory patches
  at extraordinary vertices.
- **Reference shape plus deformation.** Terzopoulos, Metaxas, *Deformable superquadrics*, IEEE PAMI 13 (1991): a
  superellipsoid with global deformation parameters plus local displacements - the same idea as a cylinder or ellipsoid
  with a superimposed polynomial field. The floating frame of reference is the analogy within multibody dynamics.

## 4. The concept

### 4.1 The interface: a rigid motion plus polynomial deformation coordinates

The mesh nodes $i$ of an interface get surface parameters $(u_i, v_i)$ on a **reference surface**
$\mathbf{S}(u, v)$ - a plane, a cylinder, a sphere, an ellipsoid (a torus or a surface of revolution later) - fitted to
their reference positions $\mathbf{X}_i$ once, in Python. The motion of the nodes is split as

$$
\mathbf{x}_i \approx \bar{\mathbf{x}} + \mathbf{R} \left( \mathbf{X}_i + \sum_k \Phi_k(u_i, v_i)\, \mathbf{a}_k \right),
$$

with the rigid part $(\bar{\mathbf{x}}, \mathbf{R})$ as `MarkerSuperElementRigid` computes it (the weighted mean and
the best-fit or alternative rotation, RG22.2), and a polynomial deformation field in the co-rotated frame: the basis
$\Phi_k$ a tensor product of Legendre polynomials in $(u, v)$ (orthogonal, so the coefficients are well conditioned) up
to a degree $n$, each with three vector components $\mathbf{a}_k$, the rigid motions removed from the basis. The
coefficients are the weighted least-squares fit

$$
\mathbf{a} = \mathbf{P} \left( \mathbf{R}^T (\mathbf{x} - \bar{\mathbf{x}}) - \mathbf{X} \right),
$$

with a constant projector $\mathbf{P}$ ($n_a \times 3 n_{nodes}$), precomputed in Python from the weights (areas) and
the basis at the nodes. So:

- degree 0 (no deformation coordinates): today's RBE3-like marker;
- deformation coordinates left free: RBE3 - the interface deforms as the mesh wants, loads are distributed;
- deformation coordinates constrained to zero: RBE2 on the polynomial space - the interface keeps its shape
  (rigid);
- deformation coordinates tied to those of another interface: the extended RBE3 of the request, a connection that
  transmits the deformation up to degree $n$ - bending of the cross-section, ovalization of a tube, warping - and is
  exact for the deformations in the polynomial space (a patch test).

The marker - `MarkerSuperElementSurface`, on `ObjectSolidFEM`, `ObjectFFRFreducedOrder` (the projector applied to the
modes, precomputed, like `precomputeMarkerModes`) and `ObjectGenericODE2` - gives the pose with its Jacobians, as
`MarkerSuperElementRigid` does, plus the vector $\mathbf{a}$ and its Jacobian $\mathbf{P}(\ldots)$ - linear in the
nodal coordinates up to the rotation. It works on the coordinate subset of its mesh nodes (RG22.2.5).

### 4.2 The connectors on it

- **Tied interfaces** (two meshes, or a mesh and an FFRF body): equal poses (6 equations, or a penalty) and equal
  deformation coordinates (or a penalty on their difference); the two interfaces need the same reference surface and
  basis, which the Python constructor checks. Test: a cantilever cut in two meshes of different size, tied, against
  one mesh - the error of the tip displacement and of the stresses near the cut, for degrees 0 (RBE3), 1, 2, 3.
- **Beam to solid**: the node of a beam on the rigid part; the deformation coordinates free (RBE3) or zero (RBE2-like);
  later coupled to the cross-section of a beam with warping.
- **Loads**: a force and torque distributed by the weights (as today), and a pressure given as a polynomial in
  $(u, v)$.

### 4.3 The surface for contact

The deformed surface is $\mathbf{x}(u, v) = \bar{\mathbf{x}} + \mathbf{R} \left( \mathbf{S}(u, v) + \sum_k \Phi_k(u,
v)\,\mathbf{a}_k \right)$ - smooth everywhere inside the interface (C-infinity), the analytic reference plus a
polynomial. This is the starting point for contact:

- **a sphere (and a point) against the surface**: the closest point by a local Newton iteration in $(u, v)$, started
  from the previous step, clamped to the parameter range of the interface, with the recording of `curveMarkers.md`
  section 5; the force law of the contact primitives (`ContactPrimitiveForce.h`);
- **bounding boxes**: the box of the reference surface over its parameter range (analytic for planes, cylinders,
  spheres, ellipsoids) enlarged by a bound of the deformation; the deformation in Bernstein form is bounded by its
  coefficients for any degree, so the bound is cheap and conservative - the bound "of the small influences of the
  higher orders" the request asks for;
- surface against surface, and curve against surface (RG23), in the contact module.

### 4.4 Free-form surfaces of meshes

An interface on a reference surface covers cylinders, faces, tubes, spheres and similar - most connections and many
contact surfaces of machine parts. For an arbitrary surface of a mesh (a gear tooth, a free-form part) the surface needs
patches:

| patch | continuity | cost | remark |
|---|---|---|---|
| the faces of the mesh (TET4, TET10 triangles) | C0 (the normal jumps) | lowest | what the contact module starts with |
| bicubic Bezier/Hermite on a structured quad grid | C1 | low | only for grids: extrusions, surfaces of revolution |
| quartic Bezier triangles (Krstulovic-Opara et al.) | quasi-C1 | medium | loses C1 at edge nodes |
| Gregory patches (Puso, Laursen) | G1 everywhere, also at irregular vertices | medium, rational twist terms | the established smoothing of FE meshes for contact |
| subdivision, NURBS (isogeometric) | C2 except at extraordinary vertices | high, a different discretization | not for meshes from NGsolve or Abaqus |

Recommended: free-form patches stay with the contact module; for 1.14 only this evaluation of which one, with Gregory
patches as the candidate, and a prototype measured on one surface if time allows. A curvature-continuous patch network
on arbitrary meshes (G2) has no established cheap construction.

## 5. Sub-steps

| step | content |
|---|---|
| RG24.1 | this evaluation |
| RG24.2 | the surface geometry in C++: the reference surfaces (plane, cylinder, sphere, ellipsoid), the Legendre basis in $(u, v)$, derivatives up to the second, normals, boxes, the closest point by local Newton; tests in `cUtilities` |
| RG24.3 | the fit in Python (`FEMinterface`): the surface parameters of the interface nodes on a reference surface, the weights, the projector $\mathbf{P}$; patch tests: polynomial displacements up to degree $n$ reproduced exactly |
| RG24.4 | `MarkerSuperElementSurface` on `ObjectSolidFEM`, `ObjectFFRFreducedOrder`, `ObjectGenericODE2`: the pose of `MarkerSuperElementRigid` plus the deformation coordinates, the Jacobians, numerical-Jacobian tests |
| RG24.5 | the connectors: tied interfaces (constraint and penalty), RBE2 by fixed deformation coordinates, beam to solid; the study of the split cantilever over the degree; the manual section on interfaces (RBE2, RBE3 and the polynomial interface) |
| RG24.6 | contact of a sphere with a surface marker (rigid and deformable); tests: a ball on a cylinder (analytic), a ball on a deforming tube |
| RG24.7 | the evaluation of free-form patches for meshes (Gregory patches), for the contact module |

Questions to the maintainer:

1. The extended RBE3 as one marker with the deformation coordinates (`MarkerSuperElementSurface`), and the RBE2/RBE3
   behaviour chosen by the connector (free, fixed or tied coordinates) - or the choice in the marker?
2. Legendre polynomials in $(u, v)$ on the reference surface: enough as the deformation space, or is a local
   (piecewise) field over the interface wanted already in 1.14 (more coordinates, local refinement)?
3. The free-form patches (section 4.4) after 1.14 with the contact module - agreed?
