# The solid elements inside

How `ObjectSolidFEM` (a mesh of one or several element types), `ObjectSolidTetrahedron` (one tetrahedron) and `ObjectSolidElement` (one
hexahedron, wedge or pyramid) compute: the shared element kernel, the integration, the materials and their history,
the outputs, the faces and the pressure on them, the parallel tasks, the heat equation of the mesh, the element types beyond the
tetrahedra and meshes of several types, the decisions and the measurements. For whoever changes these objects; the theory a user needs is the manual section
{ref}`sec-theory-solids`, the parameters are on the item pages, the materials are items of their own
(`definitions/itemDefsMaterials.py`).

## 1. Files and objects

| file | contents |
|---|---|
| `src/Solids/SolidKernel.h` | namespace `Solids` (alias `SolidTetrahedron`): reference data, the element forces and their analytic Jacobian (with `AddGeometricStiffness`, the geometric stiffness of a stress, which `MeshEvaluator` shares), the numerical Jacobian, the strain energy, J2 plasticity and Maxwell branches, the outputs, heat conduction, the distributed loads; includes the four headers below |
| `src/Solids/SolidElementTypes.h` | `SolidElementType` and per type a `SolidElementInfo` (`ElementInfo(nNodes)`, raising for a number of nodes without a type): the natural coordinates of the nodes, the four corners of the orientation, the faces S1, S2, ..., the point counts of the forces (the default rule, the reduced one of Hex20 and the full one of the others, and the full rule) and of the mass, the allowed point counts, whether plasticity and history are allowed; the sizes `typeMaxNodes = 20`, `typeMaxFaceNodes = 8`, from which the kernel takes `maxNodes`, `maxCoordinates = 60`, `maxPoints = 27` and its local arrays; the seven types in `solidElementTypes`, the order of the tables of the shape functions and rules; `exudyn.cFEM.ElementTypeInfo(numberOfNodes)` gives a table to Python |
| `src/Solids/SolidShapeFunctions.h` | the shape functions, the natural coordinates of the nodes, the shape functions at the integration points; bound in `exudyn.cFEM` by `src/Pymodules/PySolidShapeFunctions.h` with the Newton inverse map `LocalPosition`, which `FEMmodel.GetEmbeddedPoint` uses |
| `src/Solids/SolidIntegrationRules.h` | the integration rules, keyed by the type (its number of nodes) and the number of points; the number of points of `numberOfIntegrationPoints` and `enforceFullIntegration` |
| `src/Solids/SolidFaces.h` | the face nodes and shape functions, the face mass matrix, the forces of a pressure and their stiffness; the shape functions bound as `exudyn.cFEM.FaceShapeFunctions` with the closest point `FaceClosestPoint`, which `FEMmodel.TieSurfaces` uses |
| `src/Solids/SolidObjects.h` | what the two objects share and that does not depend on the object: the material item, the context of a user law, its user functions |
| `src/System/CMaterialSolid.h` | the solid laws as free functions on `CMaterial`: St. Venant-Kirchhoff (`MaterialSolidBasic`) in closed form, Neo-Hooke and Mooney-Rivlin through the derivatives of $\psi(I_1, I_2, I_3)$, one routine for $\Sm$ and $\mathbb{D}$ |
| `src/ImplObjects/CObjectSolidFEM.cpp` | the mesh: a `CObjectSuperElement` on NodePoint nodes, the element matrix `elementNodes`, tasks, triplets |
| `src/ImplObjects/CObjectSolidTetrahedron.cpp` | one element: a body (FiniteElement) on 4 or 10 NodePoint, a dense block; the data node of the history |
| `src/ImplObjects/CObjectSolidElement.cpp` | `ObjectSolidElement`, one element of the types beyond the tetrahedra (Hex8, Hex20, Wedge6, Wedge15, Pyramid5), as `ObjectSolidTetrahedron` without history; `src/Pymodules/PySolidMeshOutputs.h` gives the nodal outputs of a mesh of any of the seven types |
| `src/Solids/SolidSingleElement.h` | namespace `SolidObjects`: the single element as templates on the object - reference data, forces, Jacobians, mass, loads, outputs, drawing -, shared by `ObjectSolidTetrahedron` and `ObjectSolidElement` |
| `src/Pymodules/PySolidMeshEvaluator.h` | `exudyn.cFEM.MeshEvaluator`: the kernel on a mesh of one type without a system - the reference data once, then the forces, the tangent, its directional derivative (central difference of the element tangents), the geometric stiffness of given point stresses, the projected element forces, the strain energy; the CSR pattern of the 3 x 3 blocks of the node neighbours, the elements greedily colored so that the elements of a color share no node and are assembled in parallel without locks, the colors in order, so that the sums do not depend on the threads; `exudyn.FEM.nonlinear.MeshEvaluator` holds one per type |
| `python/exudyn/FEM/` | `FEMmodel.CreateBlockMesh` (`meshGenerators.py`), `GetSolidElements`, `GetSolidElementFaces` (`mesh.py`); `CreateSolidFEM`, `CreateSolidElementsFromFEM`, `InitialStressFromFunction` (`nonlinear.py`, imported as `exudyn.FEM.nonlinear`) |

Both objects call the same kernel functions with the same parameters, so that a mesh and the same mesh of single
elements agree to round-off (`solidFEMTest.py`). TET4 and TET10 are one object each; the number of nodes decides
(Abaqus C3D4/C3D10 order, the mid nodes on the edges 0-1, 1-2, 2-0, 0-3, 1-3, 2-3).

**The single element as a view.** With `activeElement = False` an `ObjectSolidTetrahedron` adds nothing to the
equations, while its outputs, markers, sensors and drawing work on the coordinates of its nodes - the nodes and the
data node of an element of a mesh. A view gives a point inside the mesh (`MarkerBodyPosition`, `SensorBody`); it does
not refer to the mesh, the two objects stay independent (a view with other parameters shows another stress).
`CreateSolidElementsFromFEM` copies the parameters of the mesh once: nodes, data node, temperatures, initial stress
of the element. The system skips an inactive body everywhere it contributes - residual, Jacobian, mass matrix, M q_tt
per body, the mass inverse of the explicit solvers -, while loads on it act (#3527).

## 2. Kinematics, forces, Jacobian

Total Lagrangian on the reference positions $\mathbf{X}_i$ (NodePoint reference coordinates) and the displacements $\uv_i$
(the NodePoint coordinates): $\Hm = \sum_i \uv_i \otimes \nabla_X N_i$, $\Fm = \Im + \Hm$,
$\Em = \frac{1}{2}(\Fm\tp\Fm - \Im) = \frac{1}{2}(\Hm + \Hm\tp + \Hm\tp\Hm)$, computed in the last form
(`MaterialSolid::GreenLagrangeStrain`), and the hyperelastic laws with $J - 1$ and $\ln J$ of $\Hm$ and
$\Im - \Cm^{-1} = 2\Cm^{-1}\Em$, so that the round-off of the stress scales with the strain (#4151),
$\Sm$ and $\mathbb{D} = \partial\Sm/\partial\Em$ from the law, the forces $\fv_i = \int_{V_0}\Fm\Sm\nabla_X N_i\,dV$
on the left-hand side and the tangent
$\Km_{ij} = \int_{V_0}(\nabla_X N_i\tp\Sm\nabla_X N_j\,\Im + \Bm_i\tp\mathbb{D}\Bm_j)\,dV$ (Voigt order xx, yy, zz,
yz, xz, xy, engineering shear strains). The elements compute with the displacements, not with differences of
positions: the positions left a round-off residual of 5e-8 of the weight of a steel block, above the Newton tolerance;
$\frac{1}{2}(\Fm\tp\Fm - \Im)$ left one of $10^{-16}$ of the Young's modulus in the stress at any strain, a floor of the
residual in the stiff columns of an enriched reduced basis.
With `linearKinematics` the strain is $\mathrm{sym}(\nabla_X\uv)$ and the law the linear elasticity of its small-strain
limit. For a material without history and user law (`MaterialIsLinearForLinearStrain`) `CObjectSolidFEM` then computes
$\Km_e$, $\Dm_e$ and the forces $\fv_{0,e}$ at $\uv = \dot\uv = 0$ of each element once in `PreCompute`
(`PreComputeConstantStiffness`, serial, before the parallel loops) and evaluates $\fv_{0,e} + \Km_e\uv_e + \Dm_e\dot\uv_e$;
`numericalJacobian` keeps the evaluation at the points.

- **Rules** (`IntegrationRule`): forces with 1 point (TET4 default), 4 points of degree 2 (TET10 default, exact for the
  linear stiffness, as Abaqus C3D10), 5 points of degree 3; the mass with 4 points (TET4) or 14 points of degree 5
  (TET10, exact for straight edges).
- **Reference data** (`ReferenceData`, once, again after a change of the parameters or the material counter): per point
  the gradients $\nabla_X N_i$ and the weight times $\det\Jm_0$, per element the nodal mass matrix and $\int\rho N_i\,dV$.
- **Lumped mass**: the diagonal of the consistent matrix scaled to the element mass (HRZ); row sums would give zero
  corner masses for TET10.
- **Damping** (Rayleigh group of the material): $\alpha\Mm\dot\qv$ and the viscous stress $\beta\,\mathbb{D}_0\dot\Em$
  of the linear elasticity tensor, zero for a rigid motion; its velocity part in the Jacobian by `factorODE2_t`.
- **Jacobian**: analytic for every law; `numericalJacobian` differentiates each element by central differences inside
  the object (60 element residuals for TET10), as a check - not the system, which would cost a residual of the whole mesh
  per coordinate.

## 3. Materials and history

The object takes one or more material items (`materialNumbers`) with a solid law, refused at `Assemble` otherwise, and
the index of the material of each element (`elementMaterials`, empty for the first); `CreateSolidFEM` gives a mesh with
materials per element set one object. Every loop over the elements takes the material of the element: the constant
stiffness needs all materials linear, a data node of the history has the size of its element's material (zero
coordinates without history), the capacities of the heat equation are summed per node in `PreCompute`. The nodal outputs
average over the elements of the node's material, the first of its elements in `materialNumbers` (`NodeMaterialIndex`),
the same in `MeshNodalOutputs`. The material items
themselves - the category, the active groups, the change counter - are in [materials.md](materials.md).

- **Thermal expansion**: nodal `temperature`, interpolated at the points; $\Fm = \vartheta\Fm_e$ with
  $\vartheta = 1 + \alpha_T(T - T_0)$, $\Sm = \vartheta\,\Sm(\Fm_e)$, $\mathbb{D} = \mathbb{D}(\Fm_e)/\vartheta$, the energy
  $\vartheta^3\psi(\Fm_e)$; with `linearKinematics` the strain minus $(\vartheta - 1)\Im$. The outputs give total
  strains. A changed temperature recomputes the reference data (#3533).
- **Mean dilatation** (`meanDilatation`, #3544): the volumetric energy $U = \frac{K}{2}(\theta - 1)^2$ with the element
  volume ratio $\theta = v/V$, the isochoric part at the points; needs `MaterialSolidMooneyRivlin`, whose parts are apart.
- **History**: one `NodeGenericData` per element (`dataNodeNumber`, `dataNodeNumbers` aligned with the rows
  of `elementNodes`), nPoints x nHistory data coordinates, the size from the material and checked at `Assemble`. The
  residual reads the history of the start of the step and performs the local update, so that it stays a function of
  the coordinates, safe in the threads; `PostNewtonStepBody` repeats the update with the converged coordinates and
  writes the current data coordinates, returning 0 for the built-in laws (the nonlinearity is in the residual) and the
  largest error of the `postNewtonUserFunction` of a `MaterialSolidUser`. A rejected step restores the data
  coordinates with the state.
- **The user law** (`MaterialSolidUser`, #3688-#3691): `MaterialSolid::UserStress` (evaluateUserFunctions.cpp) calls
  `stressUserFunction(mbs, t, itemNumber, X, E, E_t, h0, h, parameters)` for $[\Sm,\, \hv_1]$ and its two tangents by
  $\Em$ and $\dot\Em$ - of a recording by its Jacobian, of a Python function by central differences. $\hv_0$ is the
  history of the start of the step, $\hv$ the current one, $\hv_1$ the update written by the residual as for J2. A
  `SymbolicEvaluationScope` puts the values of the integration point (`UserLawPointValues`: temperature, position,
  displacement, velocity) into the context of the thread, which `mbs.GetObjectOutputBody(itemNumber, type, X)` and
  `mbs.systemData.GetTime` read in a recording. A Python law runs in the main thread only (the object is then
  serial). `postNewtonUserFunction` is called in `PostNewtonStepBody`, serially, with $\hv$ of the converged solve,
  returns $[\varepsilon_{PN},\, \Delta t_{rec},\, \hv_{new}]$, and $\hv_{new}$ replaces the current history. The
  output `HistoryLocal` gives the history at the points and nodes.
- **J2 plasticity** (`LawPlasticityJ2`, #3545): additive in the Green-Lagrange strain, $\Em = \Em_e + \Em_p$, linear
  isotropic hardening, radial return with the consistent tangent; 7 values per point ($\Em_p$, the equivalent plastic
  strain); only with `MaterialSolidBasic`, without temperature and mean dilatation. A point within 1e-10 of the yield
  surface counts as elastic (round-off of the stress, #3570). Valid for small strains with large rotations.
- **Generalized Maxwell** (`LawViscoelasticMaxwell`, #3551): up to 8 deviatoric branches $2G_k(\mathrm{dev}\,\Em -
  \Em_{v,k})$, backward Euler of $\tau_k\dot\Em_{v,k} = \mathrm{dev}\,\Em - \Em_{v,k}$, 6 values per branch and point;
  not with plasticity, temperature or mean dilatation.
- **Initial stress** (`initialStress`, #3597): $\Sm = \Sm_{law} + \Sm_0$ per point, $\mathbb{D}$ unchanged, so that the
  geometric stiffness carries the stress stiffening; in J2 the trial stress includes $\Sm_0$; the energy adds
  $\Sm_0:\Em$ so that `PotentialEnergy` stays the potential of the forces; a rigid rotation turns $\Sm_0$ with the body.
  Stored per integration point (48 bytes per point), the form all codes read (Abaqus `SIGINI`); other forms are Python
  helpers that write it. Not through a load: the term depends on $\Fm$ and would lose the geometric stiffness. A
  stress out of equilibrium is brought there by `SolveStatic` first, as Abaqus `*GEOSTATIC`.

## 4. Outputs

- At a local position of the element (`GetObjectOutputBody`): evaluated at the position, from the displacements.
- At a mesh node (`GetObjectOutputSuperElement`, contour colors): each element of the node evaluated at the node,
  averaged over these elements (`nodeElementsStart`, `nodeElements`).
- Values that exist only at the integration points are taken at a position as the linear field fitted to the points
  by least squares (`PointFieldAt`: through the 4 points of TET10, the one value of TET4): the plastic strain (#3596),
  the initial stress, and with plastic history the stresses (`StrainOrStressAt`, #3598). The mean of the points gave
  too low values at a surface; the stress of the strain at a node minus the fitted plastic strain is no elastic strain
  of the material and exceeded the yield stress at higher loads (a refined clip: 399 MPa at nodes against 343 MPa at
  the points; with the field of the point stresses 363 MPa, the extrapolation to the corners).
- At the integration points (`mbs.GetObjectOutputIntegrationPoints`, `GetOutputVariableIntegrationPoints` of
  `CObjectBody`): positions, displacements, strains and stresses of the points themselves, also the initial stress of
  another model on the same mesh.

## 5. The faces and the pressure on them

The faces of the elements are those of Abaqus (S1, S2, ... as 0, 1, ...), from the table of the type
(`SolidElementInfo`, `FaceNodes`): the corners ordered so that the normal points out of a positively oriented element,
then the mid nodes of the face edges 0-1, 1-2, ...; `FEMmodel.GetSolidElementFaces` and `GetSolidElementFaceNodes`
take the same table in Python (`_solidElementFaces` of `mesh.py`). `src/Solids/SolidFaces.h` has what is computed on
them, for faces of 3, 4, 6 and 8 nodes:

- `FaceShapeFunctions`: the triangle on the edges 0-1 and 0-2, the bilinear and the serendipity quadrilateral on
  $[-1, 1]^2$, the corners counterclockwise seen from outside, then the mid nodes of the edges 0-1, 1-2, 2-3, 3-0;
- `FaceMassMatrix`, $\int N_i N_j\, dA$ of the convection (section 9);
- `FacePressureForces`, $\fv_i = -p\int N_i(\xv_{,\xi}\times\xv_{,\eta})\,d\xi\,d\eta$ with 1 point (3-node face),
  6 points (6-node face, degree 4), 2x2 or 3x3 Gauss points (4- and 8-node quadrilaterals, whose integrand is of
  degree 2 and 5 in each direction), exact also for warped and curved faces, and the follower stiffness from
  $d(\mathbf{a}\times\mathbf{b}) = -\tilde{\mathbf{b}}\,d\mathbf{a} + \tilde{\mathbf{a}}\,d\mathbf{b}$.

The solid objects have no pressure parameters: a pressure is the load `LoadSurfacePressure` on a surface marker, and
both surface markers that give it call `FacePressureForces`, the one place of the face integration and its follower
stiffness. The load, its modes and its path through the system are in [surfaces.md](surfaces.md) section 7.

## 6. The mesh in the parallel loops

One mesh of $10^5$ elements is one item; it gives the system several tasks instead (#3530):
`CObject::NumberOfTasks`, `ComputeODE2LHSTask`, `ComputeJacobianODE2Task`, `CObjectBody::ComputeMassMatrixTask`, one
task per `elementsPerTask` elements (default 64; in a mesh of several types the cost of that many elements of the
mean cost, points x nodes^2 each), put into the task lists of {doc}`parallelRegions` like items. The
Jacobian and the mass matrix are appended as element triplets (900 per TET10), not summed into a fixed pattern: the
factorization costs 60-80 percent of a step and the Jacobian 2-7 percent, so a pattern did not pay. Single elements
are items of the loops as they are.

The block of `perfSolidFEM.py` with finer meshes, 10 steps of the generalized-alpha method, EigenSparse, Ryzen 9
9950X:

| | 1 thread | 8 threads |
|---|---:|---:|
| TET4, 24 000 elements, 14 883 coordinates: step / residuals / Jacobian | 2.58 s / 0.59 s / 0.125 s | 1.84 s / 0.10 s / 0.032 s |
| TET10, 3000 elements, 14 883 coordinates: step / residuals / Jacobian | 1.78 s / 0.29 s / 0.122 s | 1.06 s / 0.059 s / 0.035 s |

A residual of TET4 costs 0.8 µs per element. A superelement marker on mesh nodes depends on the coordinates of these
nodes only, so a load or a connector on it is differentiated by them, not by all coordinates of the object.

## 7. Markers, loads and the body

As a body the mesh has the position and velocity of its center of mass; `MarkerBodyMass` and `LoadMassProportional`
act with the mass integrals of the mesh nodes; `MarkerBodyPosition` and `MarkerBodyRigid` are refused (a view gives a
point inside an element); the superelement markers act on the mesh nodes through the base-class sums of
{doc}`superElements`, on the coordinates of their mesh nodes only:

- `MarkerSuperElementPosition` and `MarkerSuperElementRigid`: a weighted mean of mesh nodes, its position and its
  rotation;
- `MarkerSuperElementInterface`: the pose of a `MarkerSuperElementRigid` plus the amplitudes of the polynomial fields
  of an interface (`FEMmodel.GetInterface`), for `ObjectConnectorInterfaceSpringDamper`;
- `MarkerSuperElementSurface`: a surface of the faces of the tetrahedra, flat on Tet4 and curved on Tet10, evaluated
  at the parameters of a patch, for contact and joints on the surface;
- `MarkerSuperElementCurve`: a curvature-continuous curve through samples, each a weighted mean of mesh nodes, as
  `MarkerBeamCurve` along a beam.

`LoadDistributed` on `MarkerBodyMass` (#3600): `CSystem::ComputeODE2SingleLoad` hands the body a `DistributedLoadField`
(`src/System/CLoad.h`: the load, the system, the time, the load number) and `ComputeDistributedLoad` of the solids
calls the kernel's `AddDistributedLoad` per element, at the points of the mass rule (4 or 14), the same points as the
mass integrals, so that `Acceleration` equals `LoadMassProportional` to round-off. The field returns its derivatives by
the position and the velocity - analytic for `Acceleration` and `Centrifugal`, central differences at the point for a
Python or symbolic user function -, and `ComputeDistributedLoadJacobian` adds $\sum_g w_g N_i N_j\, \partial\bv/\partial\xv$
as element triplets. `CSystem::JacobianODE2Loads` takes these triplets for such a load instead of differentiating it by
all coordinates of the body; with the sign and the load factor of the numerical path. The load is computed in the serial
or the parallel loop of the loads, not in the tasks of the mesh. Bodies without `HasDistributedLoad` are refused by
`MainLoadDistributed::CheckPreAssembleConsistency`; on a marker with a position the field is evaluated once at the
marker with `pointWeight` and applied as a force.

The field of a user function is not scaled by the load factor, as for every load with a user function, and
`GetLoadVector` (`mbs.GetLoadValues`, `SensorLoad`) gives the acceleration of the type `Acceleration` only. Not built:
the rigid body with points and weights, the beams and the meshes of nodes, the Euler and Coriolis forces of a rotating
frame, an exact Jacobian of a symbolic field (`loadJacobianUserFunction`), the fields of `exudyn.physics`, the
evaluation of a field in the parallel tasks of the mesh.

## 8. Verification

| test model | what |
|---|---|
| `solidTetrahedronTest.py` | the patch test (uniaxial tension, the exact homogeneous solution) for the laws, TET4 and TET10, Cauchy stress and Almansi strain, the analytic against the numerical Jacobian, the free block in rigid motion |
| `solidFEMTest.py` | mesh equal to single elements (residual, Jacobian, mass, dynamic run: 0.0); the tangent at the reference configuration equal to the Abaqus stiffness of blockC3D4/C3D10 to 1e-15, the mass to 5e-16 and 3e-15; eigenfrequencies to 1e-12; 4 threads equal to 1; the cantilever of TET10 within 0.55 percent of ObjectBeamGeometricallyExact |
| `solidThermalExpansionTest.py` | free expansion to 3e-16, the clamped stress in closed form, a bar bent by a linear temperature |
| `solidHeatEquationTest.py` | the heat equation: a cosine mode of an insulated bar against the analytic decay (amplitude 1.5e-3 TET4, 2.5e-3 TET10), a uniform heat source to 6e-13, the steady state with convection against the linear profile to 3e-12, the expansion by the computed temperature to round-off, the Jacobians ODE2-ODE1 and ODE1-ODE1 against system-wide differences (6e-8), 4 threads equal to 1, the refusals |
| `solidFEMMaterialsTest.py` | two materials as one object against one object per material on the same nodes (motion and plastic history of one material to 3e-16, nodal stresses per material to round-off), the nodal stresses against `MeshNodalOutputs` (8e-12), steady conduction through two conductivities against the piecewise linear profile (5e-12), `CreateSolidElementsFromFEM`, `DeleteMaterial`, the refusals |
| `solidMeanDilatationTest.py` | the Jacobian, the forces as the derivative of the energy, a nearly incompressible cantilever against beam theory |
| `solidPlasticityJ2Test.py`, `solidFEMPlasticityTest.py` | uniaxial loading and unloading against the analytic curve, the Jacobian at a plastic state, rejected steps leave no history, the release in one Newton step |
| `solidViscoelasticMaxwellTest.py` | relaxation against the backward Euler solution of the branches, the Jacobian with a history |
| `solidPlasticStrainNodesTest.py` | the nodal plastic strain and stress as the field of the points |
| `solidInitialStressTest.py` | relaxation of a free cube, the stress stiffening of a clamped bar against the Rayleigh quotient, the hoop stress of a ring, yield with $\Sm_0$ |
| `solidPressureTest.py`, `solidFEMPressureTest.py` | uniaxial stress exactly, the load-factor ramp, follower against reference faces, the follower stiffness, a closed surface in equilibrium, a thick-walled cylinder 0.2 percent from Lamé |
| `loadDistributedTest.py` | `LoadDistributed`: a mass point in the centrifugal field at the node and the body marker, analytic; `Acceleration` against `LoadMassProportional` (1e-12), the tetrahedra against the mesh; a rotating annular disc in plane strain 0.1 percent from the analytic solution; the Jacobians of the built-in field and of user functions of the position and the velocity against differences of the right-hand side; a symbolic user function |
| `materialItemsTest.py` | the material items: their groups, defaults, refusals and the dictionaries |
| `materialSolidUserTest.py` | user laws against the built-in laws, symbolic and Python, in threads, the temperature of the point, the Jacobian |
| `materialSolidUserHistoryTest.py` | J2 and Maxwell as user laws with a history against the built-in laws |
| `materialSolidUserPostNewtonTest.py` | a stick/slip element of the postNewtonUserFunction against `LawPlasticityJ2` |
| `solidPiezoPatchTest.py` | a piezo patch of a user law against `initialStress` and the bimetal beam theory, the charge density as history |
| `NGsolveTetrahedraImportTest.py` | the NGsolve import of TET10 in the C3D10 order, one element set per material |
| `solidElementHex8Test.py`, `solidElementHex20Test.py`, `solidElementWedgeTest.py`, `solidElementPyramidTest.py` | `ObjectSolidElement` per type: the patch test on distorted elements with each rule, a rigid rotation, the analytic against the numerical Jacobian, the mass of an affine element, the zero-energy modes, bending eigenfrequencies of `CreateBlockMesh` against TET10 |
| `solidElementReducedIntegrationTest.py`, `solidElementOutputsTest.py` | the default, full and reduced rules of each type and their zero-energy modes; every output of each type and rule against a homogeneous deformation, `MeshNodalOutputs` per type |
| `femModelElementTypesTest.py` | a `FEMmodel` of Hex8, Wedge6 and Pyramid5 blocks merged: the elements and faces per type, the matrices, the patch test across the types, the postprocessing modes, `CreateSolidFEM` as one `ObjectSolidFEM` of the types |
| `solidFEMMixedMeshDataTest.py` | one `ObjectSolidFEM` of seven separate blocks, one per type, against one `ObjectSolidFEM` per type: the heat equation with convection faces and thermal expansion, the initial stress, the data nodes of plastic tetrahedra, the outputs at the points and nodes, identical (0.0); the steady conduction through bars of Hex8+Wedge6+Pyramid5 and Hex20+Wedge15 against the linear profile (4e-12) |
| `solidFEMMixedMeshSolversTest.py` | a mesh of several types (Hex8+Wedge6+Pyramid5+Tet4, Hex20+Wedge15+Tet10) as one `ObjectSolidFEM` of `CreateSolidFEM` against one per type on shared nodes: static and generalized-alpha (1e-14), RK44 with the lumped mass and `computeMassMatrixInversePerBody` against the system inverse (5e-15), the inverse per body refused for the objects per type, DOPRI5 against the trapezoidal rule, the lumped mass, the deflection against the same cells of one type |
| `femMixedMeshImportTest.py` | a block of hexahedra, wedges and pyramids imported from Abaqus and gmsh against its all-Hex8 counterpart and a Hex20 reference (section 10) |
| `femMeshEvaluatorTest.py` | `MeshEvaluator` for the seven types: the forces against the energy, the tangent against the forces and its directional derivative against the tangent by differences, the tangent against the Jacobian of a system of `CreateSolidFEM` (round-off), the point stresses, K_G and the material part K_T - K_G against closed forms of linear fields, the projected element forces; the mixed mesh with two laws; a Newton solve against the static solver (9e-12) |

## 9. The heat equation of the mesh

`ObjectSolidFEM` with `temperatureNodeNumber` (#3916): the temperatures of the mesh nodes are the coordinates of one
`NodeGenericODE1` (reference coordinate plus coordinate), the object's ODE1 coordinates after its data nodes;
`ElementTemperatures` takes them in the configuration asked for, instead of the prescribed `temperature`, which must
then be empty.

- **Equations**: `ComputeHeatEquation` assembles per element the conduction matrix (`ConductionMatrix` of the kernel,
  the gradients and weights of the forces' rule at the offsets of the element), per convection face
  $h \int N_i N_j\, dA$ (`FaceMassMatrix`: six points on a triangle, 2 x 2 or 3 x 3 Gauss points on a quadrilateral,
  on the reference positions; the face nodes by the type of its element) and the source $q V_i$, and divides by
  the lumped capacity $\rho c V_i$. `nodalVolumes` are the HRZ-lumped volumes (`LumpedVolumes`, the lumped mass with
  density 1), computed in `PreCompute`. The ODE1 form of the system has no mass matrix of ODE1 coordinates, so the
  capacity is lumped; a uniform field heats exactly, a field across an element of a coarse cross-section deviates a
  little from the consistent capacity. All of it is written with the node count of the element, so it holds for every
  type and for a mesh of several types (#4080).
- **Jacobians**: the system's ODE1 part was dense per object (`ComputeJacobianODE1RHS` into local matrices); a mesh
  needs sparse blocks, so `CObject` has `AppendJacobianODE1RHS` (the heat equation by the temperatures, as triplets in
  the system indices) and `AppendJacobianODE2_ODE1` (the forces by the temperatures, per task), used by
  `CSystem::JacobianODE1RHS` and, for a sparse container, by the ODE2 Jacobian, serially and in the tasks; an object with
  tasks and ODE1 dependencies must give the latter (`PreComputeItemLists`). The derivative of the forces is
  $\partial \fv / \partial T_j = \sum_g w_g \Bm\tp \partial\Sm/\partial\vartheta\, \alpha_T N_j$ from `ElementForces`
  (`jacobianT`): $\partial\Sm/\partial\vartheta = (\Sm - \mathbb{D}(2\Em + \Im))/\vartheta$ for the nonlinear laws,
  with the term of $\mathbb{D}_t$ for a user law, and $-\mathbb{D}_0\Im$ in a linear element. It evaluates the element
  forces with the Jacobian again; the ODE1 right-hand side is computed serially.
- **Constant stiffness** (#3857) is off with a temperature node and thermal expansion: $\fv_0$ would depend on the
  temperatures.
- **Checks** at `Assemble`: the node type and size, an active `thermalCapacity` and a density, `heatSource`,
  `convectionFaces` and their coefficients only with the node. `CreateSolidElementsFromFEM` refuses a mesh with the
  heat equation: a single element takes no temperature node.
- **Not built**:
  - the thermoelastic heating $-T \beta_T\, \mathrm{tr}(\dot \Em)$ and the plastic dissipation as sources: they make the
    heat equation depend on the velocities and the history, with the Jacobian blocks ODE1-ODE2 and ODE1-ODE2_t;
  - a temperature node of the single elements `ObjectSolidTetrahedron` and `ObjectSolidElement`, and one temperature
    node shared by several `ObjectSolidFEM` on common nodes: each object has its own node, so separate objects conduct
    no heat across their interface (a mesh of several materials in one object of `CreateSolidFEM` conducts across them);
  - radiation on faces (nonlinear in $T$), a prescribed surface temperature (a constraint on ODE1 coordinates) and a
    heat flux load;
  - a consistent capacity matrix, which needs a mass matrix of ODE1 coordinates in the system;
  - the cost of the forces evaluated again for `AppendJacobianODE2_ODE1`, and the serial ODE1 right-hand side;
  - the thermal and the mechanical time scales differ by orders of magnitude: coupled systems with a large step of a
    thermal subsystem are the alternative to the one monolithic system;
  - the same route serves a piezoelectric solid (the electric potential as nodal unknowns, the coupling from the
    material); a field in space around moving bodies is a formulation of its own.

## 10. The element types beyond the tetrahedra and meshes of several types

`ObjectSolidElement` takes Hex8, Hex20, Wedge6, Wedge15 and Pyramid5 (Abaqus C3D8, C3D20(R), C3D6, C3D15, C3D5), the
type from the length of `nodeNumbers`; the number of nodes is the key of every kernel call, as for the tetrahedra
(`ElementInfo(nNodes)`), without templates on the type. The kernel sizes are those of Hex20 (`maxNodes = 20`,
`maxCoordinates = 60`, `maxPoints = 27`): an element matrix of 3600 values, about 150 kB of stack per thread; the
tetrahedral meshes kept their results to the bit when the sizes grew. The shape functions, node orders, faces and
rules of each type are on the item page; here what is behind them.

- **Two single elements and one mesh object.** `ObjectSolidTetrahedron` stays the single tetrahedron, with its data
  node of the history; `ObjectSolidElement` is the single element of the five other types, as slow as a single element
  is, but needed beside the mesh object for elements on the nodes of a mesh and for the views of
  `CreateSolidElementsFromFEM`. A mesh of any mix of the seven types is one `ObjectSolidFEM`, not one object per type
  on shared nodes: the mesh nodes are numbered once, so the superelement markers, the interfaces of the reduced
  bodies and the outputs of the body see the whole mesh.
- **Rules**: the hexahedra and the pyramid by tensor products of Gauss points (`EXUmath::SetGaussIntegrationRule`),
  the wedges by the points of the triangle times Gauss points along $\zeta$. The default is the full rule, for Hex20
  the reduced 2 x 2 x 2 (C3D20R); `enforceFullIntegration` chooses the full rule of every type,
  `numberOfIntegrationPoints` any rule of the type, both together are refused at `Assemble`. Hex8 and Pyramid5 have no
  reduced rule - one point would need an hourglass control. The zero-energy modes of the stiffness besides the six
  rigid body modes, counted on affine and distorted blocks of `CreateBlockMesh`: Hex20 with 8 points 6 in one element,
  n + 1 in a straight row of n cells (3 to 5 for 2 to 4 cells), 1 in a curved row, none in a mesh of at least 2 x 2
  cells across; Wedge6 with 2 points 1 in one element, none in a cell of two wedges; Wedge15 with 6 points 3 in one
  element, 1 in an affine cell of two wedges, none in a distorted one; every full rule none. So the reduced rules of
  the wedges are options only, and `CreateSolidFEM` warns about Hex20 elements with a neighbour across a face in fewer
  than two of their three directions.
- **The pyramid** is the hexahedron collapsed into the apex (Duffy); det J has the factor $(1 - \zeta)^2$ and is zero
  at the apex, so a nodal output there is the field fitted to the points (`IsSingularPoint`, $\zeta = 1$ within
  1e-12), never an evaluation. For an affine pyramid the integrands are polynomial, and the 8 and the 27 points give
  the same stiffness. Its triangles are linear and its base bilinear, conforming with Tet4 and Hex8; the faces are
  those of C3D5, orientation included.
- **What stays with the tetrahedra**: the history (J2, Maxwell, a `MaterialSolidUser` with history variables), the
  history output are refused at `Assemble` with a message naming the type (`SolidElementInfo`), in `ObjectSolidElement`
  and per element in `ObjectSolidFEM`; `FEMmodel.ConvertToTetrahedra` splits a mesh of other types for them (#4168). Thermal strain from prescribed temperatures,
  the user law without history, mean dilatation, initial stress, the distributed loads and the outputs at positions,
  nodes and points work per type. The heat equation of `ObjectSolidFEM` takes every type (section 9: the conduction
  by the gradients and weights of the element, `LumpedVolumes` and `FaceMassMatrix` by the node count), also across
  the types of one mesh; a single element takes no temperature node. A history of `ObjectSolidElement` would be a
  data node per element, as for `ObjectSolidTetrahedron`, with a `dataNodeNumber` of the item and the history tests
  per type; not built.
- **Hex8** with its full rule locks in bending, as C3D8 does, so its tests compare with fine references, not with
  Hex20; incompatible modes (C3D8I) and a B-bar formulation beyond `meanDilatation` are not built.
- **Meshes of one and of several types**: `ObjectSolidFEM` takes the elements of any mix of types, the type of an
  element from the entries of its row of `elementNodes` before the -1 padding (`RowNodeCount`); every loop takes the
  nodes, the points and the starts of the data of its element from `Layout(e)` - in a mesh of several types the
  `ElementLayout` per element, in a mesh of one type the strides of one element (`uniformLayout`), with the results
  of a mesh of one type to the bit and its speed within a few percent (#4075); the checks, the rule
  (`enforceFullIntegration`) and the refusal of the history are per element and type.
  `CreateSolidFEM` adds one `ObjectSolidFEM` for a mesh of one type or of several, its `elementNodes`
  `GetSolidElements(elementSet, padded=True)` - the rows the element numbers, so `convectionFaces` and the faces of
  `GetSolidElementFaces` fit it, and its nodes the mesh nodes of its elements in the order of the mesh -, its
  `triangleMesh` the surface of all its types together (`_SolidElementsSurface` of the blocks of the types), its
  data nodes sized by the points of each element (`_SolidPointsPerElement` from the node count before the -1 of a
  row); so `ComputeMassAndStiffnessMatrices` (`linearKinematics`, `ComputeLinearizedSystem`) and
  `ComputePostProcessingModes` (`MeshNodalOutputs` per type, the nodal values of the types weighted by their
  elements at the node) take any mix. The element numbers of a `FEMmodel` count the blocks of `elements` in their
  order, in a block the types in their order - the numbering of the imports, of `ExportToAbaqusInputFile` and of the
  sets; `GetSolidElementsByType` gives the elements per type with their numbers, `GetSolidElementFaces` the faces
  S1, S2, ... of every type (`_solidElementFaces` of `mesh.py`, the table of `SolidElementTypes.h`).
  `CreateSolidElementsFromFEM` adds an `ObjectSolidTetrahedron` or an `ObjectSolidElement` per element of the
  object, with the initial stress at the point offsets of its element. Single elements are slower than a mesh
  object: each is an item of the loops with a dense block.
- **Conformity and accuracy** (`femMixedMeshImportTest.py`): a block 1 x 0.2 x 0.2 of cubic cells, hexahedra with a
  slice of cells split into two wedges each (extruded in z, the diagonal alternating) and a slice split into six
  pyramids about a node at the centre of the cell, written as Abaqus (C3D8, C3D6, C3D5) and gmsh files (types 5, 6,
  7) by `testData/abaqus/makeMixedMeshes.py`. The two imports give the same mesh; the patch test across the types
  leaves 7e-15 of the forces at the inner nodes. Against Hex20 of 20 x 4 x 4 cells (within 2e-5 of 30 x 6 x 6), the
  relative errors of the first five eigenfrequencies of the free block (the two first bending modes, torsion, the two
  second bending modes):

  | cells | Hex8 | hexahedra, wedges and pyramids |
  |---|---|---|
  | 10 x 2 x 2 | 0.082, 0.082, 0.093, 0.119, 0.119 | 0.091, 0.181, 0.201, 0.125, 0.144 |
  | 20 x 4 x 4 | 0.021, 0.021, 0.027, 0.031, 0.031 | 0.024, 0.051, 0.062, 0.034, 0.039 |

  Both converge with $h^2$ (the errors fall by 3.2 to 3.8); the mixed mesh has up to twice the error of Hex8 in the
  modes that strain the triangles of the wedges in their plane - the bending in y and the torsion -, as the linear
  triangle is stiffer than the bilinear quadrilateral. The static tip deflection of the clamped block under a
  transverse force in z, by `CreateSolidFEM`, geometrically nonlinear: -13.4 and -3.9 percent of Hex20 for the mixed
  meshes, -13.1 and -3.8 percent for Hex8.
