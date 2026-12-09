# The interface elements inside

How the interface elements FlexibleIE and PolynomialIE extend the RBE3 and RBE2 interfaces of the Hurty-Craig-Bampton
modes by polynomial fields, how `MarkerSuperElementInterface` gives the pose and the field amplitudes of an interface,
and how `ObjectJointInterface` and `ObjectConnectorInterfaceSpringDamper` join two interfaces. What a user does, with
the measurements on the C profile, is in the manual, {ref}`sec-theory-cms-interfacetie` and the section before it in
[Modes and model order reduction](../../manual/FEMmodes.md); the rotation of the pose is that of `MarkerSuperElementRigid`
([superElements.md](superElements.md), sections 4 and 5).

## 1. The files

| file | what |
|---|---|
| `python/exudyn/FEM/CMS.py` | `FEMmodel.GetInterface`, the modes of `HCBstaticModeSelection.FlexibleIE` and `.PolynomialIE` in `ComputeHurtyCraigBamptonModes`, `InterfaceQuadrature` |
| `src/ImplMarkers/CMarkerSuperElementInterface.cpp` | `MarkerSuperElementInterface`: the pose, the amplitudes, the fields at any $(u, v)$ |
| `src/ImplObjects/CObjectJointInterface.cpp` | `ObjectJointInterface`, the poses and amplitudes equal by Lagrange multipliers |
| `src/ImplObjects/CObjectConnectorInterfaceSpringDamper.cpp` | `ObjectConnectorInterfaceSpringDamper`, an elastic layer integrated over the interface |

## 2. The interface: GetInterface

`FEMmodel.GetInterface(nodeList, weights, fields)` (at least 3 nodes; the weights of
`GetNodeWeightsFromSurfaceAreas` by default, normalized to the sum 1):

- **The frame**: the center $\mathbf{c} = \sum_i w_i\mathbf{x}_i$; the eigenvectors of the weighted second moments
  $\sum_i w_i\mathbf{r}_i\mathbf{r}_i^{\mathrm{T}}$, $\mathbf{r}_i = \mathbf{x}_i - \mathbf{c}$: the smallest is the normal, the largest the
  first in-plane axis $\mathbf{e}_1$, $\mathbf{e}_2 = \mathbf{n} \times \mathbf{e}_1$; each signed so that its largest component is
  positive, so that the two sides of a cut built from the same nodes get the same axes. `length` $l$, the radius of
  gyration $\sqrt{\lambda_2 + \lambda_3}$, is the unit of $u = \mathbf{e}_1\cdot\mathbf{r}_i/l$, $v = \mathbf{e}_2\cdot\mathbf{r}_i/l$.
- **The fields**: for a degree $d$ all monomials $u^a v^b$, $1 \le a + b \le d$, along each of the three axes; or the
  named ones, `'stretch'` ($u\,\mathbf{e}_1$, $v\,\mathbf{e}_2$), `'shear'` ($v\,\mathbf{e}_1 + u\,\mathbf{e}_2$), `'warping'`
  ($uv\,\mathbf{n}$), `'bending'` ($u^2\mathbf{n}$, $v^2\mathbf{n}$). Gram-Schmidt in $\langle\mathbf{A}, \mathbf{B}\rangle = \sum_i
  w_i\mathbf{A}_i\cdot\mathbf{B}_i$, the six rigid motions first and not returned: the fields are orthonormal to the rigid
  motions and to each other, a field that depends on the others (its norm reduced below $10^{-8}$) is left out. So the
  amplitude of a field in a displacement is its weighted projection, and a rigid motion has no amplitudes.
- **The returned dict**: `nodes`, `weights`, `center`, `axes` $[\mathbf{e}_1, \mathbf{e}_2, \mathbf{n}]$, `length`, `uv`, `fields`
  ($3n \times k$), `coefficients` ($3k \times m$: the weighted least-squares fit of the fields at the nodes by the monomials
  $u^a v^{e-a}$, $e = 0, \ldots, d$, $a = e, \ldots, 0$, $d = 2$ for the named fields; exact for a plane interface) and
  `projector` ($(6 + k) \times 3n$: the weighted mean translation, the least-squares rotation
  $\mathbf{W}^{-1}\sum_i w_i\tilde{\mathbf{r}}_i$, $\mathbf{W} = \sum_i w_i(|\mathbf{r}_i|^2\mathbf{I} - \mathbf{r}_i\mathbf{r}_i^{\mathrm{T}})$, and
  the field amplitudes $w_i\boldsymbol{\Phi}^{(i)\mathrm{T}}$).

## 3. The modes

`ComputeHurtyCraigBamptonModes(..., computationMode, interfaceFields)` calls `GetInterface` per interface for
FlexibleIE and PolynomialIE (and refuses `interfaceFields` with the other modes) and keeps the results in
`FEMmodel.interfaces`.

- **PolynomialIE**, on the code of RBE2: the mapping $\mathbf{T}$ of the rigid motion of an interface to its nodes gets the
  fields as further columns; the static modes are $[\mathbf{T};\, -\mathbf{K}_{ii}^{-1}\mathbf{K}_{ib}\mathbf{T}]$, one per rigid motion
  and per field. The interface nodes follow the rigid motions plus the fields exactly.
- **FlexibleIE**, on the code of RBE3 (sparse mode only): the constraint rows of an interface - the weighted mean
  displacement and the weighted moment about the center - get the field rows of `projector`; the static modes are the
  solutions of the saddle-point system $\begin{bmatrix}\mathbf{K} & \mathbf{C}^{\mathrm{T}}\\ \mathbf{C} & \mathbf{0}\end{bmatrix}$,
  factorized once, for unit values of the constraints of one interface (the rotation rows with the values $\mathbf{W}$),
  the others zero. The interface is otherwise free; the eigenmodes are computed in the null space of the
  constraints of all interfaces (by the SVD of $\mathbf{C}$), so they leave all amplitudes zero.

With the frames `firstInterface` and `meanAxis` (`HCBframe`) the rigid motion of the first interface is left out; its
fields stay. `meanAxis` then removes the rigid body part of all modes. Without fields FlexibleIE is RBE3 and PolynomialIE RBE2.

## 4. MarkerSuperElementInterface

The marker holds a `CMarkerSuperElementRigid` (`rigidMarker`) with its own `bodyNumber`, `meshNodeNumbers`,
`weightingFactors`, `localHT` and `rotationMode` (`SetRigidMarker`, after every parameter change), which gives the pose:
position, rotation, velocities and their Jacobians are those of `MarkerSuperElementRigid`. Its type is that of a rigid
marker plus `Marker::Coordinates`; the amplitudes $\mathbf{a}$ are `vectorValue`, their rates `vectorValue_t`, their Jacobian
`jacobian`, in the columns of the pose.

- **`PostAssemble`**: the pose marker is assembled; with `interfaceLength`, the coordinates $(u, v)$ of the mesh nodes
  from their weighted center along `interfaceAxes` (`nodeCoordinates`, the integration points of the layer). On
  `ObjectFFRFreducedOrder` (a superelement with a reference frame) the field modes $\mathbf{A} = \sum_i
  w_i\boldsymbol{\Phi}^{(i)\mathrm{T}}\boldsymbol{\Psi}^{(i)}$ ($k \times n_{modes}$, `fieldModes`) from `interfaceFields` and the
  mode basis.
- **The amplitudes**: on `ObjectFFRFreducedOrder` $\mathbf{a} = \mathbf{A}\mathbf{q}_m$, the Jacobian $[\mathbf{0} \,|\, \mathbf{A}]$ in the
  columns of the rigid node and the modal coordinates. On a superelement whose mesh nodes are nodes (`ObjectSolidFEM`, `ObjectGenericODE2`),
  the displacements relative to the best-fit rigid motion $\mathbf{R}$ of the interface (`rotationMode` BestFit),
  $a_j = \sum_i w_i\boldsymbol{\Phi}_j^{(i)}\cdot(\mathbf{R}^{\mathrm{T}}(\mathbf{x}_i - \bar{\mathbf{x}}) - (\mathbf{X}_i - \bar{\mathbf{X}}))$,
  the Jacobian $w_i\boldsymbol{\Phi}^{(i)\mathrm{T}}\mathbf{R}^{\mathrm{T}}$ in the columns of the mesh node, without the derivatives of
  $\mathbf{R}$ and of the mean, which the fields, orthogonal to the rigid motions, do not see to first order; the rate
  likewise.
- **`EvaluateFields(u, v)`**: the $3 \times k$ fields at any point of the interface from `interfaceFieldCoefficients`, in
  the order of the monomials of `GetInterface`.
- `interfaceFields` changed after Assemble raises a ModelError at the next evaluation; `NumberOfInterfaceFields`
  gives the users the number of fields of a marker, 0 for any other marker.

## 5. ObjectJointInterface

$6 + \max(k_0, k_1)$ algebraic equations, the amplitude of a side zero beyond its fields (a rigid marker has none, so
it holds the fields of the other side at zero):

$$
\mathbf{p}_1 - \mathbf{p}_0 = \mathbf{0}, \qquad \mathrm{skew}(\mathbf{A}_0^{\mathrm{T}}\mathbf{A}_1) = \mathbf{0}, \qquad \mathbf{a}_1 - \mathbf{a}_0 = \mathbf{0},
$$

the middle one the axial vector of the skew-symmetric part. At velocity level the relative velocity, the rows of the
rotation equations (`JointInterfaceRotationRows`, the derivatives of the skew part by the variations of the columns of
$\mathbf{A}_0$ and $\mathbf{A}_1$) times the relative angular velocity, and $\dot{\mathbf{a}}_1 - \dot{\mathbf{a}}_0$. `ComputeJacobianAE`
is analytic, from the position, rotation and amplitude Jacobians of the markers. The multipliers are the force, the
torque and the generalized forces of the fields: `Force` the multipliers, `ForceLocal` and `TorqueLocal` in the frame
of marker 0, `Coordinates` $\mathbf{a}_1 - \mathbf{a}_0$.

## 6. ObjectConnectorInterfaceSpringDamper

`ComputeLayer`: the axes $\mathbf{E}$ and the length $l$ of the interface marker of side 0, or of side 1 if side 0 is
rigid; the integration points $(u_i, v_i)$ and weights $w_i$ are the `nodeCoordinates` and `weightingFactors` of that
marker, or `integrationPoints` and `integrationWeights`. Per point:

- $\mathbf{X} = l(u\,\mathbf{e}_1 + v\,\mathbf{e}_2)$, the same in the frames of both markers, which coincide in the reference
  configuration; per side $\mathbf{y}_s = \mathbf{X} + \boldsymbol{\Phi}_s(u, v)\mathbf{a}_s$, $\mathbf{x}_s = \mathbf{p}_s + \mathbf{R}_s\mathbf{y}_s$,
  its velocity with $\boldsymbol{\omega}_s$ and $\dot{\mathbf{a}}_s$;
- the relative displacement and velocity in the axes $\mathbf{R}_0\mathbf{E}$; the traction $\mathbf{t} = \mathrm{diag}(k_t, k_t,
  k_n)\Delta\mathbf{u} + \mathrm{diag}(d_t, d_t, d_n)\Delta\dot{\mathbf{u}}$, or `tractionUserFunction(mbs, t, itemNumber, pointIndex,
  u, v, displacement, velocity)`;
- the force $\mathbf{f} = w\,\mathbf{R}_0\mathbf{E}\mathbf{t}$ on side 1 and $-\mathbf{f}$ on side 0, through the Jacobian of the point,
  $\mathbf{J}_{pos} + (\mathbf{R}\mathbf{y}) \times \mathbf{J}_{rot} + \mathbf{R}\boldsymbol{\Phi}\mathbf{J}_a$, applied transposed (a side without
  columns, a marker on the ground, is skipped).

The sums of the point forces and of their moments about the marker of side 0 are `ForceLocal` and `TorqueLocal`;
`Coordinates` is $\mathbf{a}_1 - \mathbf{a}_0$. The Jacobian is computed numerically. With a linear law the resultant
stiffness follows from the moments of the weights - $k_n A$ axially, $k_t I_p$ in torsion, $k_n I_y$, $k_n I_z$ in bending -
and that of the fields from $\sum_i w_i\boldsymbol{\Phi}_i^{\mathrm{T}}\mathbf{K}\boldsymbol{\Phi}_i$, so the fields are coupled to the rigid
motion by the geometry.

**`InterfaceQuadrature(sectionGeometry, interface, order, subdivisions, normalize)`**: the points and weights of a
simplified section in the coordinates of the interface - Gauss in the radius and equal angles for a circle, an ellipse
or a tube, a triangle rule (order 1 or 2) on the triangles of a polygon, `subdivisions` refining both -, so that their
moments are those of the area, while the node weights follow the mesh.

## 7. Decisions

| decision | reason |
|---|---|
| the names FlexibleIE and PolynomialIE (interface elements), not RBE... | RBE means rigid body element |
| FlexibleIE first, on the RBE3 code; PolynomialIE on the RBE2 code | FlexibleIE locks less and converges to the one body with the degree; PolynomialIE stays on the stiff side |
| the fields orthonormal to the rigid motions in the weighted inner product | the amplitudes are projections, a rigid motion has none, and the pose of `MarkerSuperElementRigid` stays the rigid part |
| the interface marker composes a `MarkerSuperElementRigid` | one rotation of an interface for all users, with its modes and its tangent operator |
| a *joint* is the constraint (`ObjectJointInterface`), a *connector* the spring-damper; no "tie" | as `ObjectJointGeneric` and `ObjectConnectorRigidBodySpringDamper`; a tie in FE codes is a kinematic constraint |
| equal amplitudes, not equal displacements per node | the weak (mortar-like) equality in the space of the fields; a constraint per node would over-constrain the reduced bodies |
| the spring-damper a layer integrated over the interface, not resultants on the pose and the amplitudes | the stiffness of the fields has a physical meaning, and per-point laws (a gap, cohesion, regularized friction) can be written; a linear law contains the resultants |
| the fields at any point by their polynomial coefficients in the marker | the integration points of the layer need not be the mesh nodes |

## 8. Tests

`interfaceElementsTorsionTest.py` (the C profile cut into two reduced bodies: RBE2, RBE3, FlexibleIE and PolynomialIE
against the one body), `interfaceGenericODE2Test.py` (two linear `ObjectGenericODE2` blocks joined by the joint and by
the layer against one block, the amplitudes against the projection relative to the best-fit motion),
`interfaceSpringDamperFFRFTest.py` (the joined C profile statically, against `ObjectSolidFEM`
at 0.3 rad, after a moment step; a reduced half joined to a solid half), `interfaceJointFFRFTest.py` (the joint against
the stiff spring-damper, its multipliers, a rigid body on a reduced end, the stresses of the joined profile),
`interfaceLayerTest.py` (two rigid bodies joined by a layer of four points against the resultant formulas; a bilinear
layer by the traction user function; a reduced block joined to the ground at its nodes, at given points and at the
points of `InterfaceQuadrature`; the field coefficients against the fields at the nodes).
