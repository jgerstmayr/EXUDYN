(sec-theory-solids)=
# Solid finite elements

Exudyn has geometrically nonlinear solid finite elements: tetrahedra with 4 and 10 nodes (TET4, TET10), one element as
[](#sec-item-objectsolidtetrahedron); hexahedra, wedges and pyramids, one element as
[](#sec-item-objectsolidelement); and a whole mesh of elements of one type or of several types as one object,
[](#sec-item-objectsolidfem). All are computed by the same
element formulas - only the shape functions, the integration points and the faces are those of each type -, so that a
mesh and the same mesh of single elements give the same results to round-off. This page is the theory they share:
the element, the strains, the equations, the integration, the materials and their history, the loads and the
outputs. The item pages give what is particular to each object - its parameters, the layout of its data, its own
options, the shape functions and node orders of the other types.

The elements are **total Lagrangian**: all quantities are referred to the reference configuration of the mesh, the
coordinates are the displacements of the nodes, and there is no reference frame - a large rotation of the body is
carried by the nodes. For a body that moves as a whole with small deformation, [](#sec-item-objectffrfreducedorder)
on modes of the same mesh is usually much cheaper; the solid elements are for large deformations, plasticity,
contact of the mesh nodes and other nonlinear effects.

## The workflow: a mesh and its objects

A mesh comes from a `FEMmodel`, made by its generators or imported, see {ref}`sec-fem-femmodel`.
[`CreateSolidFEM`](#sec-fem-createsolidfem)`(mbs, fem, material, elementSet, ...)` of `exudyn.FEM.nonlinear` then adds the nodes (`NodePoint`), one object `ObjectSolidFEM` with the elements of the mesh
or of an element set, of one type or of several - its `elementNodes` are `fem.GetSolidElements(elementSet,
padded=True)`, one row per element number, the rows of the smaller elements ending with -1 -, and, for a material with
a history, one data node per element. A mesh of several materials stored per element set is one `ObjectSolidFEM` with all of them; several calls
with `elementSet` and the `nodeNumbers` of the first give several objects on shared nodes. Elements of different types
conform where they share a face of the same nodes, as a hexahedral mesh with wedges and pyramids imported from Abaqus
or gmsh (see {ref}`sec-fem-femmodel`). The material is a material item or the number of one,
`mbs.AddMaterial(...)` ([](#sec-item-materialsolidbasic) and the other material types). `CreateSolidElementsFromFEM` adds single elements
on the nodes of mesh elements, e.g. an inactive element as a view of one element of the mesh (section
{ref}`sec-theory-solids-views`): [](#sec-item-objectsolidtetrahedron) for a tetrahedron,
[](#sec-item-objectsolidelement) for the other types.

## The element

The nodes are in the order of Abaqus C3D4 and C3D10: the corners $0, 1, 2, 3$, positively oriented,
$(\pv_1 - \pv_0) \times (\pv_2 - \pv_0) \cdot (\pv_3 - \pv_0) > 0$, and for TET10 the mid nodes of the edges 0-1, 1-2,
2-0, 0-3, 1-3, 2-3. Positions in the element are given by the natural coordinates $(\xi,\, \eta,\, \zeta)$, which are
the barycentric coordinates $L_1 = \xi$, $L_2 = \eta$, $L_3 = \zeta$, $L_0 = 1 - \xi - \eta - \zeta$; corner $k$ is at
$L_k = 1$. The shape functions are $N_k = L_k$ for TET4, and for TET10

$$
N_k = L_k (2 L_k - 1) \ \text{at corner}\ k, \qquad N_{kl} = 4 L_k L_l \ \text{at the mid node of the edge}\ k\text{-}l .
$$

The geometry and the displacements are interpolated with the same functions (isoparametric): with the reference
positions $\mathbf{X}_i$ and the displacements $\uv_i$ of the nodes, $\mathbf{X}(\xi) = \sum_i N_i \mathbf{X}_i$ and
$\xv = \mathbf{X} + \sum_i N_i \uv_i$. TET10 elements may have curved edges in the reference configuration.

The other types, of [](#sec-item-objectsolidelement) and [](#sec-item-objectsolidfem), in the node order of Abaqus as
well, take the same formulas with their own shape functions in the natural coordinates of the type:

| type | nodes | Abaqus | shape functions |
|---|---|---|---|
| Hex8, Hex20 | 8, 20 | C3D8; C3D20R, C3D20 | trilinear; quadratic (serendipity) |
| Wedge6, Wedge15 | 6, 15 | C3D6, C3D15 | the triangle times a line, linear; quadratic |
| Pyramid5 | 5 | C3D5 | the hexahedron collapsed into the apex, linear on its triangles |

## Strains

The displacement gradient, the deformation gradient and the Green-Lagrange strain are

$$
\Hm = \sum_i \uv_i \otimes \nabla_X N_i , \qquad \Fm = \Im + \Hm , \qquad
\Em = \frac{1}{2} \left( \Fm\tp \Fm - \Im \right) = \frac{1}{2} \left( \Hm + \Hm\tp + \Hm\tp \Hm \right) ,
$$

with the gradients $\nabla_X N_i$ in the reference configuration, computed once. They are evaluated with the
displacements rather than with differences of positions, and the strain with the last form, of $\Hm$: so the round-off
of the strain and the stress scales with the strain, and stays far below the Newton tolerance for a large or stiff body
at small deformation; the laws of Neo-Hooke and Mooney-Rivlin are evaluated in the same way, with $\ln J$ and the
deviators of $\Em$ from $\Hm$. The rate of the strain is $\dot\Em = \mathrm{sym}(\Fm\tp \dot\Fm)$, zero for a rigid
body motion.

All strains and stresses are written as Voigt vectors in the order $[xx,\, yy,\, zz,\, yz,\, xz,\, xy]$, the strains with
the engineering shear strains $2 E_{yz}$, $2 E_{xz}$, $2 E_{xy}$, the order of `FEMmodel.ComputePostProcessingModes`.

With `linearKinematics`, the element is geometrically linear: the strain is the small strain
$\Em = \frac{1}{2}(\Hm + \Hm\tp)$ of the displacement gradient $\Hm = \Fm - \Im$, and the stress is that of the
linear elasticity $\mathbb{D}_0$ of the small-strain limit of the material, $\Sm = \mathbb{D}_0 \Em$ (with the
history laws their small-strain versions).

## The equations of motion

The principle of virtual work over the reference volume $V_0$ gives for the nodal coordinates $\qv$

$$
\Mm \ddot\qv + \fv_{int}(\qv, \dot\qv) = \fv_{ext} ,
$$

with the internal forces of node $i$, of the second Piola-Kirchhoff stress $\Sm$,

$$
\fv_i = \int_{V_0} \Fm\, \Sm\, \nabla_X N_i \, \mathrm{d}V ,
$$

and the constant mass matrix $\Mm_{ij} = \int_{V_0} \rho\, N_i N_j \, \mathrm{d}V\, \Im$. With `lumpedMass`, the mass is
the diagonal of the consistent matrix scaled to the mass of the element (HRZ lumping): $\rho V/4$ per node for TET4; for
TET10 the corners get little mass and the mid nodes most of it - the row sums would give the corners zero mass.

**Damping**, the group damping of the material ([](#sec-item-lawdampingrayleigh)): the force $\alpha \Mm \dot\qv$ and the
viscous stress $\beta\, \mathbb{D}_0\, \dot\Em$ of the linear elasticity tensor, added to $\Sm$ in the forces; it
vanishes for a rigid body motion. The damping ratio of a mode of the eigenfrequency $\omega$ is
$\zeta = \alpha/(2\omega) + \beta\omega/2$.

**The Jacobian** is analytic: the tangent stiffness of a law with $\mathbb{D} = \partial\Sm/\partial\Em$,

$$
\Km_{ij} = \int_{V_0} \left( \nabla_X N_i\tp\, \Sm\, \nabla_X N_j\, \Im + \Bm_i\tp\, \mathbb{D}\, \Bm_j \right) \mathrm{d}V ,
$$

the geometric and the material part, with the strain-displacement matrices $\Bm_i$ of the current $\Fm$; the
derivatives of the damping forces by the positions and by the velocities. With `numericalJacobian` each element is
differentiated by central differences of its forces instead, as a check. The tangents of the history laws are their
consistent tangents (section {ref}`sec-theory-solids-history`), so that Newton's method converges quadratically also
when the material yields.

(sec-theory-solids-integration)=
## Integration

The forces and the tangent are integrated with `numberOfIntegrationPoints` points; 0 is the default, 1 point for TET4
and 4 points for TET10. The mass uses a rule of its own, exact for elements with straight edges: 4 points for TET4 and
14 points for TET10. The rules, in the barycentric coordinates $(L_0, L_1, L_2, L_3)$, all permutations of the values
given, with the weights summing to $1/6$, the volume of the unit tetrahedron:

| points | degree | points | weight each | used for |
|---|---|---|---|---|
| 1 | 1 | $(\frac{1}{4}, \frac{1}{4}, \frac{1}{4}, \frac{1}{4})$ | $\frac{1}{6}$ | the forces of TET4 (default) |
| 4 | 2 | $(a, b, b, b)$, $a = 0.5854101966$, $b = 0.1381966011$ | $\frac{1}{24}$ | the forces of TET10 (default, as Abaqus C3D10), the mass of TET4 |
| 5 | 3 | the centroid; $(\frac{1}{2}, \frac{1}{6}, \frac{1}{6}, \frac{1}{6})$ | $-\frac{2}{15}$; $\frac{3}{40}$ | the forces, on request |
| 14 | 5 | $(c_1, d_1, d_1, d_1)$, $(c_2, d_2, d_2, d_2)$, $(c_3, c_3, d_3, d_3)$ | $w_1$, $w_2$, $w_3$ | the mass of TET10 (Walkington) |

with $c_1 = 0.7217942491$, $d_1 = 0.0927352503$, $w_1 = 0.0122488405$; $c_2 = 0.0673422422$, $d_2 = 0.3108859193$,
$w_2 = 0.0187813210$; $c_3 = 0.4544962959$, $d_3 = 0.0455037041$, $w_3 = 0.0070910035$. One point makes TET4 the
constant-strain tetrahedron; 4 points integrate the linear stiffness of TET10 exactly. The integration points are the
points of the history and of the initial stress, and those of `mbs.GetObjectOutputIntegrationPoints`.

The hexahedra and the pyramid are integrated with products of the Gauss rules on a line, below, $2 \times 2 \times 2$
or $3 \times 3 \times 3$ points, the wedges with the rules of the triangle times Gauss points along the line. The
default is the full rule of each type, which has no zero-energy modes besides the rigid body modes, and for Hex20 the
reduced rule $2 \times 2 \times 2$, as C3D20R: without locking and more accurate in bending than the full rule.
`enforceFullIntegration` chooses the full rule of every type, $3 \times 3 \times 3$ points for Hex20, and
`numberOfIntegrationPoints` any rule of the type by its number of points. A single Hex20 element, or a row of them with
one element in two of the directions, has zero-energy modes with the reduced rule and needs `enforceFullIntegration`;
`CreateSolidFEM` warns about the Hex20 elements with a neighbour across a face in fewer than two of their three
directions. The trilinear Hex8 locks in bending, as C3D8 does: a thin structure in bending needs several elements over
its thickness. The rules of each type are listed on the page of [](#sec-item-objectsolidelement);
`FEMmodel.ComputeMassAndStiffnessMatrices` takes the same options.

(sec-integrationpoints)=
### Gauss and Lobatto rules on a line

The rules on a line are also used by the beam elements and by contact. Their interval is $[-1,1]$, so that the
weights sum to 2. The points $\xi_{ip}$ and weights $w_{ip}$ of the Gauss rules, named by the polynomial degree they
integrate exactly:

| **type/order** | **point 0** | **point 1** | **point 2** | **point 3** |
|---|---|---|---|---|
| Gauss 1 | 0 |  |  |  |
| Gauss 3 | $-\sqrt{1 / 3}$ | $\sqrt{1 / 3}$ |  |  |
| Gauss 5 | $-\sqrt{3 / 5}$ | 0 | $\sqrt{3 / 5}$ |  |
| Gauss 7 | $-\sqrt{3 / 7 + \sqrt{120} / 35}$ | $-\sqrt{3 / 7 - \sqrt{120} / 35}$ | $\sqrt{3 / 7 - \sqrt{120} / 35}$ | $\sqrt{3 / 7 + \sqrt{120} / 35}$ |
|  |  |  |  |  |
| **type/order** | **weight 0** | **weight 1** | **weight 2** | **weight 3** |
| Gauss 1 | 2 |  |  |  |
| Gauss 3 | 1 | 1 |  |  |
| Gauss 5 | $5 / 9$ | $8 / 9$ | $5 / 9$ |  |
| Gauss 7 | $1 / 2 - 5 / (3 \sqrt{120})$ | $1 / 2 + 5 / (3*\sqrt{120})$ | $1 / 2 + 5 / (3*\sqrt{120})$ | $1 / 2 - 5 / (3*\sqrt{120})$ |

The points $\xi_{ip}$ and weights $w_{ip}$ of the Lobatto rules:

| **type/order** | **point 0** | **point 1** | **point 2** | **point 3** |
|---|---|---|---|---|
| Lobatto 1 | -1 | 1 |  |  |
| Lobatto 3 | -1 | 0 | 1 |  |
| Lobatto 5 | -1 | $-\sqrt{1/5}$ | $\sqrt{1/5}$ | 1 |
|  |  |  |  |  |
| **type/order** | **weight 0** | **weight 1** | **weight 2** | **weight 3** |
| Lobatto 1 | 1 | 1 |  |  |
| Lobatto 3 | $1/3$ | $4/3$ | $1/3$ |  |
| Lobatto 5 | $1/6$ | $5/6$ | $5/6$ | $1/6$ |

Further integration rules are in the C++ code of Exudyn, file `BasicLinalg.h`.

## The material

A single element takes one material item (`materialNumber`), which must have an active solid law; `ObjectSolidFEM`
takes one or more (`materialNumbers`), with the index of the material of each element in `elementMaterials`, so that a
mesh of several materials is one object - `CreateSolidFEM` creates it from the materials stored per element set
(`FEMmodel.SetMaterial`). Its nodal outputs are averaged at each node over the elements of one material, at a node of
several materials the first of them in `materialNumbers`, as stresses and strains jump between materials. The material item gives
at each integration point the stress $\Sm(\Em)$ and its tangent $\mathbb{D}$; its groups add the damping, the thermal
expansion, plasticity or viscoelasticity:

| law | page | stress |
|---|---|---|
| St. Venant-Kirchhoff | [](#sec-item-materialsolidbasic) | $\Sm = \lambda\, \mathrm{tr}(\Em)\, \Im + 2\mu\, \Em$; Hooke's law in a linear element; for small strains at large rotations |
| compressible Neo-Hooke | [](#sec-item-materialsolidneohooke) | from $\psi(\Cm, J)$, for large strains, also in compression |
| compressible Mooney-Rivlin | [](#sec-item-materialsolidmooneyrivlin) | from $\psi(\bar I_1, \bar I_2, J)$, with `meanDilatation` near incompressibility |
| a user law | [](#sec-item-materialsoliduser) | the stress of a symbolic or Python function of $\Em$, $\dot\Em$ and a history |

The hyperelastic laws are evaluated by the derivatives of their strain energy by the invariants of $\Cm = \Fm\tp\Fm$,
$\Sm = 2\, \partial\psi/\partial\Cm$ and $\mathbb{D} = 4\, \partial^2\psi/\partial\Cm^2$, in closed form. The potential
energy of an element is $\int_{V_0} \psi \, \mathrm{d}V$ with the integration rule of the forces.

The combinations: `LawPlasticityJ2` needs `MaterialSolidBasic` and works without nodal temperatures and without mean
dilatation; `LawViscoelasticMaxwell` works with every solid law but the user law, not together with plasticity, nodal
temperatures or mean dilatation; the user law takes no $\beta$ damping and no Maxwell branches - its function gives
viscous stresses itself.

For examples and first models, `exudyn.materials.StandardMaterial` gives a `MaterialSolidBasic` with typical values of
common materials at room temperature - steels, cast iron, aluminium, titanium, copper, glass, concrete, the plastics
ABS, PLA and PMMA, and a soft rubber -, e.g. `mbs.AddMaterial(StandardMaterial(MaterialName.Steel))`, see
[](#sec-materials-standardmaterial); they are no design values.

Beams and plates take the material through their sections: `exudyn.materials.BeamSectionFromMaterial(material,
sectionGeometry)` gives the [BeamSection](#sec-beamsection) of a homogeneous linear elastic section - the stiffness
$\mathrm{diag}(EA, kGA, kGA, GJ, EI_y, EI_z)$ with the shear correction $k$ of the shape, the damping $\beta$ times the
stiffness from the Rayleigh damping of the material, the mass and inertia per length - for a polygon, a circle or
ellipse and a tube (`RectangularSection`, `CircularSection`, `TubeSection`); `PlateSectionFromMaterial(material,
thickness)` the [PlateSection](#sec-platesection) of an isotropic plate. The cables, the 2D beams and the plate take a
section as `sectionData`, the beam generators as `beamSection`, `ShellMesh` as `plateSection`
(`TestModels/beams/beamSectionFromMaterialTest.py`).

## Thermal expansion

With the nodal temperatures `temperature`, interpolated at the integration points, and the group `thermalExpansion`
([](#sec-item-lawthermalexpansion)) of the material, a material point is stretched by
$\vartheta = 1 + \alpha_T (T - T_0)$ without stress. The deformation gradient is split into the thermal stretch and
the elastic part, $\Fm = \vartheta \Fm_e$, and the law is evaluated with $\Fm_e$:

$$
\Sm = \vartheta\, \Sm(\Fm_e), \qquad \mathbb{D} = \frac{1}{\vartheta}\, \mathbb{D}(\Fm_e), \qquad \psi = \vartheta^3 \psi(\Fm_e) ,
$$

per unit reference volume. A linear element subtracts the thermal strain $(\vartheta - 1)\Im$. The strain outputs are
the total strains, the stress outputs those of the elastic part. The temperatures `temperature` are prescribed: a
`preStepUserFunction` may change them, and each change computes the reference data of the element again. In a mesh
they may instead be computed by the heat equation, next section.

(sec-theory-solids-heat)=
## The heat equation

`ObjectSolidFEM` with `temperatureNodeNumber` computes its nodal temperatures: they are the coordinates of a
`NodeGenericODE1`, one per mesh node, solved together with the displacements in one system. Heat is conducted in the
reference configuration, with the conductivity $k$ of the group `thermalConduction`
([](#sec-item-lawthermalconduction)) and the specific heat $c$ of the group `thermalCapacity`
([](#sec-item-lawthermalcapacity)) of the material:

$$
\rho\, c\, \dot T = \nabla_0 \cdot (k\, \nabla_0 T) + q \quad \text{in } V_0, \qquad
-k\, \nabla_0 T \cdot \nv_0 = h\, (T - T_a) \quad \text{on the convection faces} ,
$$

with the heat source $q$ per unit reference volume (`heatSource`), the heat transfer coefficient $h$ and the ambient
temperature $T_a$ of the faces (`convectionFaces`, `convectionCoefficients`, `ambientTemperatures`); the remaining
surface is insulated. With the shape functions of the element, the conduction matrix
$K_{T,ij} = \int_{V_0} k\, \nabla_0 N_i \cdot \nabla_0 N_j\, dV$ is integrated with the rule of the forces of the
element, exact for the tetrahedra with straight edges, and the convection matrix $H_{ij} = \int_A h\, N_i N_j\, dA$
with six points on a triangle and 2 x 2 or 3 x 3 Gauss points on a quadrilateral of 4 or 8 nodes. The heat equation
holds for every element type, also across the types of one mesh. The heat capacity and the heat source are lumped to the nodes as the mass is with `lumpedMass`,
$C_i = \rho c V_i$ and $Q_i = q V_i$ with the lumped volume $V_i$ of node $i$, so that the temperatures are first order
equations,

$$
\dot \mathbf{T} = \Cm^{-1}\left(\mathbf{Q} - \Km_T \mathbf{T} - \Hm (\mathbf{T} - \mathbf{T}_a)\right) .
$$

The lumping keeps a uniform heating exact; a temperature that varies over the cross-section of one element shows a
small deviation from the consistent capacity, which decays with the mesh. The thermal expansion of the previous section
acts with these temperatures, and the Jacobians by them - of the heat equation and of the forces,
$\partial \fv / \partial T_j = \int_{V_0} \Bm\tp \frac{\partial \Sm}{\partial \vartheta}\, \alpha_T N_j\, dV$ - are
analytic. The implicit solvers integrate the temperatures with the displacements; the static solver with
`staticSolver.constrainODE1Coordinates = False` gives the steady state $\dot \mathbf{T} = \mathbf{0}$. The heat
generated by the deformation - thermoelastic heating and plastic dissipation - is not taken into account.

## Mean dilatation

With `meanDilatation` and `MaterialSolidMooneyRivlin`, whose energy is split into an isochoric and a volumetric part,
the volumetric energy $U = \frac{K}{2}(\bar J - 1)^2$ is taken with the mean dilatation $\bar J = v / V$ of the element -
its current volume $v = \int_{V_0} J\, \mathrm{d}V$ over its reference volume $V$ - and the isochoric part at the
integration points: one pressure $p = K(\bar J - 1)$ per element. The element then does not lock for a bulk modulus
$K \gg \mu$; a coarse mesh of TET10 is somewhat too soft instead (a cantilever with 16 x 2 x 2 cells and $K = 1000\mu$:
1.03 of the converged deflection, 0.94 without), and both converge with the mesh.

(sec-theory-solids-history)=
## The history at the integration points

Plasticity, viscoelasticity and a user law with history variables keep a state at each integration point, the
**history**. It is stored in a `NodeGenericData` per element, as data coordinates, point after point: the values of
point $g$ are the data coordinates $g\, n_h, \ldots, g\, n_h + n_h - 1$, with $n_h$ the size per point that
`mbs.GetMaterialHistorySize(materialNumber)` gives for the material of the element - 7 for `LawPlasticityJ2` (the plastic strain $\Em_p$ in Voigt form
with engineering shear, and the equivalent plastic strain $\alpha$), 6 per branch of `LawViscoelasticMaxwell` (its
viscous strain), `numberOfHistoryVariables` of `MaterialSolidUser`. The history is part of the system state: it is
restored with a rejected step, written to the solution file with the data coordinates and read by a restart.

The scheme is that of an implicit integration of the local evolution: the forces of an element use the history of the
**start of the step**, $\hv_0$, and compute from it and the current strain the updated history $\hv_1$ and the stress;
the update is part of the forces, a function of the coordinates, so the Newton iteration sees a smooth equation with
the consistent tangent, and the threads can compute the elements in any order. After the converged Newton iteration
of a step the element computes the update once more and writes $\hv_1$ into its data node, which becomes $\hv_0$ of the
next step.

**J2 plasticity** ([](#sec-item-lawplasticityj2)), additive in the Green-Lagrange strain, $\Em = \Em_e + \Em_p$, with
linear isotropic hardening $H$ and the radial return:

1. the trial stress of the elastic strain of the start of the step, $\Sm_{tr} = \mathbb{D}_0 (\Em - \Em_{p,0})$ (plus
   an initial stress), its deviator $\mathbf{s}$ and $q = \sqrt{\frac{3}{2}\, \mathbf{s} : \mathbf{s}}$;
2. $f = q - (\sigma_y + H \alpha_0)$; for $f \le 0$ (within a relative $10^{-10}$) the step is elastic, $\Sm = \Sm_{tr}$;
3. otherwise $\Delta\gamma = f / (3\mu + H)$, $\Sm = \Sm_{tr} - 3\mu \frac{\Delta\gamma}{q} \mathbf{s}$,
   $\Em_p = \Em_{p,0} + \frac{3}{2} \frac{\Delta\gamma}{q} \mathbf{s}$ (engineering shear), $\alpha = \alpha_0 + \Delta\gamma$,
   with the consistent tangent
   $\mathbb{D} = \mathbb{D}_0 - 6\mu^2 \frac{\Delta\gamma}{q}\, \mathbb{I}_{dev} + 6\mu^2 \left( \frac{\Delta\gamma}{q} - \frac{1}{3\mu + H} \right) \mathbf{n} \otimes \mathbf{n}$,
   $\mathbf{n} = \mathbf{s}/|\mathbf{s}|$.

A point on the yield surface within round-off counts as elastic, so that each step starts with the elastic tangent, the
exact one for unloading. The formulation is valid for small strains with large rotations.

**Generalized Maxwell viscoelasticity** ([](#sec-item-lawviscoelasticmaxwell)): each branch $i$ adds the stress
$2 G_i (\Em^{dev} - \Em_{v,i})$, with the viscous strain integrated by the backward Euler method over the step $\Delta t$
(in a static solve the step of the load factor),
$\Em_{v,i} = \Em^{dev} - \frac{\tau_i}{\tau_i + \Delta t} (\Em^{dev} - \Em_{v,i,0})$, and its consistent tangent.

**The user law** ([](#sec-item-materialsoliduser)): the function gets $\hv_0$ and the history as stored now, and returns
the stress and $\hv_1$; its optional `postNewtonUserFunction` is called at each point after a converged Newton
iteration and may switch the history - stick and slip, a crack open or closed -, upon which the step is solved again
(see the section on material laws of [](#sec-symbolicuserfunctions-material-laws)).

## Initial stress

`initialStress` gives a second Piola-Kirchhoff stress $\Sm_0$ at each integration point, which is added to the stress
of the law, $\Sm = \Sm(\Em) + \Sm_0$, with $\mathbb{D}$ unchanged. In the reference configuration it equals the Cauchy
stress in global coordinates; it turns with the element. It acts in the forces, in the geometric stiffness - the stress
stiffening of a prestressed part, which `linearKinematics` does not have -, in the strain energy $\psi + \Sm_0 : \Em$,
in the trial stress of J2 plasticity, and in the stress outputs. An initial stress that is not in equilibrium - a
traction on a free surface - makes the body move until it is; a static solution first finds that state.
`mbs.GetObjectOutputIntegrationPoints` gives the points and their stresses, the initial stress of another model on the
same mesh; `InitialStressFromFunction` in `exudyn.FEM.nonlinear` evaluates a function of the reference position at the points.

(sec-theory-solids-pressure)=
## Surface pressure

A pressure $p$ on faces of the elements is `LoadSurfacePressure` on a `MarkerSuperElementSurface` of an
`ObjectSolidFEM` or on a `MarkerNodesSurface` of the nodes of single elements; it gives the nodal forces

$$
\fv_i = -p \int_A N_i\, \nv\, \mathrm{d}A = -p \int N_i \left( \xv_{,\xi} \times \xv_{,\eta} \right) \mathrm{d}\xi\, \mathrm{d}\eta ,
$$

with the shape functions $N_i$ of the face - a triangle of 3 or 6 nodes, a quadrilateral of 4 nodes (bilinear) or 8
nodes (serendipity) - and the outward normal $\nv$; a positive pressure pushes into the body. The faces of the elements
are those of Abaqus, S1, S2, ... as 0, 1, ...: of C3D4 and C3D10 face 0 through the corners 0, 1, 2, face 1 through 0, 1,
3, face 2 through 1, 2, 3, face 3 through 0, 2, 3, with the mid nodes of their edges for TET10; the quadrilaterals of
the hexahedra and wedges and the base of the pyramid as `FEMmodel.GetSolidElementFaces` lists them.
`GetSolidElementFaceNodes` gives them as rows of nodes for the markers, of one face size per marker. The integral is
exact, with 1 point for a 3-node and 6 points for a 6-node face, 2x2 and 3x3 Gauss points for the quadrilaterals of 4
and 8 nodes; for a flat 3-node face
$\fv_i = -\frac{p}{6}(\xv_1 - \xv_0) \times (\xv_2 - \xv_0)$ at each corner, for a flat 6-node face the corners get
nothing and the mid nodes a third each. With `pressureMode = Follower` the pressure acts on the current face and the
Jacobian contains its derivative, the follower stiffness - in a dynamic simulation with
`timeIntegration.computeLoadsJacobian = 1`, which is off by default; with `Reference` on the reference face, as constant
forces. On the floating frame bodies `ObjectFFRF` and `ObjectFFRFreducedOrder` the pressure acts with `BodyFixed` on the
reference faces turning and moving with the frame.
The static solver scales the pressure with its load factor, as it scales the other loads; a `loadUserFunction` gives
the pressure in time.

## Distributed loads

A `LoadDistributed` on the `MarkerBodyMass` of a solid object is integrated element by element at the points of the
mass rule, $\Qm = \sum_g w_g\, \mathbf{N}\tp(\xi_g)\, \bv(\pv_g, \pv_{0,g}, \vv_g, \rho)$ with the weights $w_g$ of the
reference volume, so that a field linear in the position, as the centrifugal field, is integrated exactly; its
derivatives by the coordinates and the velocities are added at the same points. `LoadMassProportional` on
`MarkerBodyMass` acts with the mass integrals $\int_{V_0} \rho N_k\, \mathrm{d}V$ of the nodes.

## Outputs

At a position $(\xi, \eta, \zeta)$ of an element: `StrainLocal` $= \Em$ and `StressLocal` $= \Sm$ of the reference
configuration, `Strain` the Euler-Almansi strain $\frac{1}{2}(\Im - \Fm^{-\mathrm{T}}\Fm^{-1})$ and `Stress` the Cauchy
stress $J^{-1}\Fm\Sm\Fm\tp$ in global coordinates, evaluated at the position itself from the displacements; the stresses
are those of the elastic law, without damping. Values that exist only at the integration points - the plastic strain
`StrainPlasticLocal`, the history `HistoryLocal`, the initial stress, the stresses of a plastic element - are taken at a
position as the linear field fitted to the points by least squares; for TET4 with one point the value of the point.
`Temperature` is the interpolated nodal temperature.

At a node of a mesh, as for the contour colors and `SensorSuperElement`, the output of each element of the node at the
node, averaged over these elements. With the contour component -1, a stress gives its von Mises stress and a strain
its equivalent strain $\sqrt{\frac{2}{3}\, \mathbf{e}' : \mathbf{e}'}$ of the deviatoric part $\mathbf{e}'$.

(sec-theory-solids-views)=
## The single element and the mesh

`ObjectSolidFEM` is one object for a mesh of any size, of one element type or of several: each row of `elementNodes`
is an element, the number of its nodes gives its type, and in a mesh of several types the rows of the smaller elements
are padded with -1 to the columns of the largest. The parallel loops of the solver get one task per `elementsPerTask`
elements - in a mesh of several types per the cost of that many elements of the mean cost, the integration points
times the square of the nodes of an element -, so that one mesh is computed on all threads; its mass matrix and
Jacobian are sparse triplets, for the sparse solvers. As a body it has the position and velocity of its center of mass; the superelement
markers (`MarkerSuperElementPosition`, `MarkerSuperElementRigid`) act on its mesh nodes, `MarkerNodePosition` on a single
node.

`ObjectSolidTetrahedron` and `ObjectSolidElement` are bodies of one element: `MarkerBodyPosition`, `MarkerBodyRigid` and `SensorBody` reach any
point in it. With `activeElement = False` it adds nothing to the equations - no mass, no forces, no distributed load -,
while its outputs, markers and drawing work on the coordinates of its nodes: a **view** of an element of a mesh, which
gives a point inside the mesh, e.g. for a sensor or a joint. `CreateSolidElementsFromFEM` adds such views of the
elements of an `ObjectSolidFEM` with the data node, the temperatures and the initial stress of their element.

(sec-theory-solids-mixedmesh)=
## A mesh of several element types

A mesh of hexahedra, wedges, pyramids and tetrahedra, linear or quadratic, imported (see {ref}`sec-fem-femmodel`) or
merged from the blocks of the generators (`FEMmodel.Merge`), is one `ObjectSolidFEM` of `CreateSolidFEM`, the same
object as for one type, and works as one body with every solver:

- the static solver, the implicit solvers with the consistent or the lumped mass, and the explicit solvers with
  `lumpedMass = True`, also with `timeIntegration.explicit.computeMassMatrixInversePerBody`, which inverts the masses of
  the mesh nodes summed over the elements of all types;
- gravity and `LoadDistributed` on its `MarkerBodyMass`, the superelement markers on mesh nodes of any type,
  `LoadSurfacePressure` on a `MarkerSuperElementSurface` per face size (triangles and quadrilaterals in two markers);
- the heat equation across the types, several materials (one per element set), the initial stress at the points of each
  element, the stresses and strains at the nodes averaged over the elements of all types, the surface drawn as one
  triangle mesh;
- views of single elements of any type by `CreateSolidElementsFromFEM`.

What a mesh of several types does not take:

- a material with a history (plasticity, viscoelasticity, a user law with a history) for elements other than the
  tetrahedra; `FEMmodel.ConvertToTetrahedra()` splits the other types into tetrahedra first;
- a nonzero `numberOfIntegrationPoints` that is not a rule of every type of the mesh, which for tetrahedra together with
  the other types is any nonzero number; the `ObjectSolidFEM` refuses it at `Assemble`,
  `FEMmodel.ComputeMassAndStiffnessMatrices` when called - the default rules (0) or `enforceFullIntegration` apply to
  every type;
- `computeMassMatrixInversePerBody` with several objects on the nodes of one mesh - one `ObjectSolidFEM` per element
  set or type, or active single elements -, as each body inverts its own masses: the explicit solver refuses it at the
  start, as it refuses any bodies sharing a node that is not fixed to the ground by `CoordinateConstraint`; one object
  of the whole mesh, or `computeMassMatrixInversePerBody = False`, gives the correct masses.

Elements conform only where they share a face of the same nodes: the triangles of tetrahedra meet the quadrilaterals
of hexahedra, wedges or pyramid bases in a mesh merged from blocks of the generators, and the field is then not
continuous across that face. The test model `solidFEMMixedMeshSolversTest.py` solves bars of Hex8, Wedge6, Pyramid5 and
Tet4 blocks and of Hex20, Wedge15 and Tet10 blocks with the static, implicit and explicit solvers against one object
per type on the same nodes.

## Accuracy and limits

- TET4 with one point is the constant-strain element: stiff in bending, it needs fine meshes; TET10 with 4 points
  converges fast. A cantilever of TET10 comes within 0.55 percent of the geometrically exact beam with a few elements
  over the height.
- Hex8 with its full rule locks in bending, as Pyramid5 and Wedge6 do: a structure in bending needs several elements
  over its thickness; Hex20 with its default rule converges fast. A block of 10 x 2 x 2 cubic cells of Hex8 has its
  first eigenfrequency 8 percent above the converged one, 2 percent with 20 x 4 x 4 cells; the same cells with a slice
  of wedges and one of pyramids 9 and 2.4 percent, up to twice that in the modes that strain the triangles of the
  wedges in their plane (femMixedMeshImportTest.py).
- St. Venant-Kirchhoff loses stability in large compression (the force of a uniaxial compression has its largest
  magnitude at the stretch $1/\sqrt{3}$); use Neo-Hooke for large compressive strains.
- Nearly incompressible materials lock without `meanDilatation`.
- A material with a history is available for the tetrahedra only, `ObjectSolidTetrahedron` and the tetrahedra of
  `ObjectSolidFEM`; in a mesh of several types a history material is allowed for its tetrahedra.
  `FEMmodel.ConvertToTetrahedra()` splits the hexahedra, wedges and pyramids of a mesh into tetrahedra - Hex8, Wedge6
  and Pyramid5 into Tet4, Hex20 and Wedge15 into Tet10 -, conforming between neighbours and with the element, node and
  surface sets kept, so that a history material takes the whole mesh; Tet4 is stiffer in bending than Hex8, Tet10
  comes close to Hex20 (femConvertToTetrahedraTest.py). The heat equation is that of `ObjectSolidFEM`, of any element
  types; a single element takes no temperature node.
- The test models that verify the theory are listed in the developer documentation of the solid elements,
  {doc}`/docs/dev/internals/solidTetrahedra`.
