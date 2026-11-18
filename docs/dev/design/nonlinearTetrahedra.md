# Geometrically nonlinear tetrahedra

A design note of revision2026c step RG22.1 (#3453). It covers linear (TET4) and quadratic (TET10) tetrahedra on
NodePoint coordinates, total Lagrangian, with the mass matrix, the internal forces and an analytic Jacobian, for meshes
imported through `FEMinterface` (NGsolve, Abaqus). There are two objects: a **mesh object** for computation and a
**single element** for access to one element. The note also covers what the elements take from the material items
([materials.md](materials.md)), the extensions (history variables, damping, thermo-mechanics, incompressibility,
prestress) and what the elements must provide for RG22.2 (#3451).

Nothing here is implemented. Section 10 lists the decisions taken (maintainer 2026-11-15), Section 11 the efficient
mode, and Section 12 the sub-steps.

## 1. What exists

| what | where | what it gives |
|---|---|---|
| a nonlinear TET4 as a user item | `python/TestModels/userTetrahedronTest.py` (#2988, #3104) | ObjectUserBody on four NodePoint, St. Venant-Kirchhoff, consistent mass, Python user functions; patch test (uniaxial tension, exact $\Fm = \mathrm{diag}(a,b,b)$) and the kinetic energy of a moving cube. **The prototype of the element formulas**; numerical Jacobian, one Python call per element. |
| a nonlinear mesh as one object | `FEMinterface.CreateNonlinearFEMObjectGenericODE2NGsolve` (`python/exudyn/FEM.py:3523`) | ObjectGenericODE2 on all NodePoint, St. Venant-Kirchhoff by an NGsolve `Variation`, force and Jacobian user functions calling `a.Apply` and `a.AssembleLinearization`; needs NGsolve at run time, Python per residual, a re-sorted CSR per Jacobian. A reference for the validation. |
| linear tetrahedra for postprocessing | `FEM.py:913` (`class Tet4`) | linearized strain and stress per element, for the FFRF postprocessing |
| meshes | `FEMinterface` (`FEM.py:1954`): `nodes['Position']`, `elements = [{'Name', 'Tet4' or 'Tet10': array}]`, `surface` with `Trigs` and `Trigs6`, `nodeSets` with weights, `elementSets`, sparse `massMatrix`/`stiffnessMatrix` | Abaqus C3D4/C3D10 (and C3D10H/MH/HS) import as `Tet4`/`Tet10` (`FEM.py:2300-2303`); the Tet10 mid nodes in the Abaqus order 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (`FEM.py:3247`, #2709). The NGsolve import stores `Tet4` (`meshOrder=1`) or `Tet10` (`meshOrder=2`) in the same order - NETGEN's negative orientation and its order of the mid nodes converted - and one element set per material of the mesh (#3528). |
| test meshes with reference matrices | `python/TestModels/testData/abaqus/blockC3D4.inp`, `blockC3D10.inp` with `_MASS1.mtx`, `_STIF1.mtx`; `testData/netgenTestMesh.npz` | the linear limit can be checked against Abaqus and NGsolve without NGsolve installed |
| superelements | `CObjectSuperElement` (`src/System/CObjectBody.h:262-400`), ObjectGenericODE2 (`definitions/itemDefsObjects.py:1485`) | mesh nodes, `MarkerSuperElementPosition/Rigid` through `InitializeMarkerInterface`/`GetMarkerLocal...` and `GetAccessFunctionSuperElement` (the base class sums over mesh nodes, [internals/superElements.md](../internals/superElements.md) §4), mesh-node output variables (`GetOutputVariableSuperElement`), the `triangleMesh` drawing with 3 or 6 columns and contour colors from mesh-node outputs |
| finite elements as bodies | the ANCF beams and the thin plate (object kind FiniteElement) | a body on several nodes with `MarkerBodyPosition`, `MarkerBodyMass`, output variables at a local position; the pattern of the single element |
| inactive objects | `CObject::IsActive()` (`src/System/CObject.h:162`); `activeConnector` of the connectors | an inactive object is skipped in the residual and the Jacobian (`CSystem.cpp:264`, `CSystemJacobians.cpp:220, 566, 609`), **not in the mass matrix** (`CSystem.cpp:69, 115` call every body) |
| sparse element matrices | `EXUmath::MatrixContainer` (`src/Linalg/MatrixContainer.h`), `AppendSubmatrixAsTriplets`, `AppendTripletsWithOffset` | an object returns its mass matrix and its Jacobian as triplets in global indices; used by ObjectGenericODE2 and ObjectFFRF (`sparseMassMatrix`, #3449; analytic Jacobian as triplets, #3447; [internals/superElements.md](../internals/superElements.md) §2, §3) |
| automatic differentiation | `EXUmath::AutoDiff<nDiff, Real>` (`src/Utilities/AutomaticDifferentiation.h:44`), `AccessFunctionsAD.h` | used for the ANCF beam curvature terms (`CObjectANCFBeam.cpp:446, 498`) and the full Jacobian of the thin plate: a templated LHS evaluated with `AutoDiff<36>`, two passes for $\qv$ and $\dot\qv$ (`CObjectANCFThinPlate.cpp:2087`) |
| history data | `CObject::GetDataVariablesSize` (`src/System/CObject.h:169`), NodeGenericData; `HasPostNewtonStepBody`/`PostNewtonStepBody` (`CObject.h:143-146`, #3195) | data coordinates are part of the system state: copied to `startOfStepState` at each step (`src/Solver/CSolverBase.cpp:969`), restored with the whole state on a step reduction (`CSolverBase.cpp:1001`), written to the solution file with `exportDataCoordinates` |
| ODE1 coupling | `CObject::ComputeJacobianODE2_ODE1` (`CObject.h:249`), used by ObjectConnectorHydraulicActuatorSimple and ObjectGenericDAE; the implicit solvers integrate ODE1 coordinates | the route for temperatures as unknowns |
| symbolic user functions | recorded expressions evaluated in C++, also in the threads of the parallel loops (#2978, `symbolicUserFunctionThreadsTest.py`), differentiated into a program by `esym.Jacobian` (#3163, symbolicSystem.md §5) | the route for a user material that runs at C++ speed |
| output variable types | `StrainLocal` (28: "Green-Lagrange strain"), `StressLocal` (29: "Second Piola-Kirchhoff stress; component -1 the Mises stress"); `Strain` (26) and `Stress` (27) reserved, "never implemented" (`definitions/outputVariableTypes.py:103-128`) | |
| surface marker and load types, reserved | `Marker::BodySurface` (10), `BodySurfaceNormal` (13, "surface pressure (uses scalar load)"), access functions `DisplacementSurfaceIntegral_q`, `DisplacementSurfaceNormalIntegral_q` (`definitions/enumTypes.py:164-203`) | declared, used by no item: the place of the surface pressure load (Section 6.5) |
| load Jacobians | `CSystem::JacobianODE2Loads` (`src/Main/CSystemJacobians.cpp:52`) | per load, numerical differentiation by the coordinates of its marker |
| GeneralContact | `AddSphereWithMarker`, `AddANCFCable`, `AddTrianglesRigidBodyBased` (`definitions/pybindGeneralContact.py:211-225`) | spheres on surface nodes work today; deformable triangles do not exist |

## 2. Architecture: a mesh object and a single element

Meshes have $10^4$ to $10^5$ elements. Two objects do the same computation and are independent of each other: the mesh
object is efficient in time and memory, the single element gives access to each element and is the simple model of a
few elements:

| | `ObjectSolidFEM`: the mesh | `ObjectSolidTetrahedron`: one element |
|---|---|---|
| purpose | large meshes: memory, time, later SIMD over batches of elements | each element as an item: a point inside it, its stress, a marker on it; small models; a view on a mesh (below) |
| kind | SuperElement (derived from `CObjectSuperElement`, like ObjectGenericODE2) | FiniteElement (a body on 4 or 10 NodePoint, like the ANCF elements) |
| creation | one `AddObject` with an element matrix (nElements x 4 or 10), as `triangleMesh` is passed today | one `AddObject` per element |
| parallelism | the object gives the system loops several tasks, one per block of elements (Section 7.2) | free: the elements are items of the system loops (`CSystem.cpp:351-372`, `CSystemJacobians.cpp:433`) |
| Jacobian | triplets in global indices into a pattern fixed at `Assemble` (below) | a dense block (TET10: 30 x 30), appended |
| mass matrix | once at `Assemble`, kept as triplets (as ObjectGenericODE2 keeps `massMatrix`), constant | per element, constant |
| markers | `MarkerSuperElementPosition/Rigid` (inherited), `MarkerNodePosition` on a mesh node | `MarkerBodyPosition` at a local position, `MarkerBodyMass`, `MarkerNodePosition` |
| loads | `LoadMassProportional` (`DisplacementMassIntegral_q` from the constant $\int\rho N_i\,dV$); surface pressure on its faces (Section 6.5) | the same per element |
| outputs | mesh-node values, averaged over the elements of a node; energies | values at a local position (the plastic strain from the field of the integration points); energies |
| drawing | one `triangleMesh` of the surface (`fem.GetSurfaceTriangles`, `GetSurfaceTriangles6`) | its faces, or nothing (`show = False`) |
| history data | a NodeGenericData, a block of data coordinates per element (Section 4.2) | the same data node and the same block as the mesh, or its own |
| RG22.2 | serves directly | - |

**The single element as a view.** `ObjectSolidTetrahedron` has a switch `activeElement` (as `activeConnector` of the
connectors). Inactive, it contributes nothing to the mass matrix, the residual and the Jacobian, but its output
variables, its markers, its sensors and its drawing work on the coordinates of its nodes - all nodes, data nodes
included, are system nodes and shared. On the nodes of an element of an `ObjectSolidFEM` it is a view of that element:

- a sensor reads the stress at any point inside the mesh;
- a `MarkerBodyPosition` on it applies a point load or a connector inside an element, and its forces go to the nodes,
  which the mesh object owns;
- the mesh needs no markers and sensors of its own beyond the superelement ones.

The views are created only where they are needed, by a Python helper (Section 5). A view does not refer to its mesh:
the two objects stay independent, and a view whose parameters differ from the mesh's shows a different stress - the
user's choice, as with any two items.

**Inactive objects in the system** (implemented, #3527, RG22.1.2). The system skips an inactive object in the residual
and the Jacobian (`CSystem.cpp:264, 484`, `CSystemJacobians.cpp:220, 566, 609`) and an inactive body also in
`ComputeMassMatrix` (dense, sparse and parallel loops) and in the Euler parameter scaling of the explicit solver;
`activeBody` of ObjectMassPoint and ObjectRigidBody makes a body inactive. An inactive body is skipped everywhere it
contributes: the mass matrix, M q_tt per body
(`AddMassTimesAcceleration`, [internals/parallelRegions.md](../internals/parallelRegions.md) §5), the mass inverse per
body of the explicit solvers. Loads are not affected (D17): a load, `LoadMassProportional` included, acts on the
body it is added to, and the user adds the gravity of a region either to the mesh or to its single elements. Markers,
sensors, outputs and drawing of an inactive body work as before; an inactive body reports its own energies, and energy
sums over the system skip it (D16).

**The same formulas, separate objects.** The element formulas (Section 3), the integration rules, the material
evaluation and the history update are templated C++ functions on the number of nodes, in one header both objects
use; the parameters have the same names and meaning (Section 5). Each object is free in how it calls them: the mesh
object may evaluate a batch of elements at once, in a structure-of-arrays layout for SIMD, which the single element
never needs. TET4 and TET10 are one element object: the number of nodes decides the type, which keeps one page of the
reference manual and one set of parameters.

Several materials or element sets: several mesh objects **on shared nodes**. The nodes are system nodes, so the
contributions of two objects add up in the system vectors and matrices. Each object refers to one material item.

Consequences for the mesh object:

- **Assembling**: the object's LTG is three coordinates per node; the element LTG is an index array (nElements x 12
  or 30) built at `Assemble` from the element matrix.
- **Jacobian sparsity**: a TET10 element gives 900 triplets, $10^5$ elements $9\cdot10^7$ triplets, about 1.4 GB of
  triplets before the system matrix sums them. The object therefore sums its own contributions into a pattern fixed at
  `Assemble` (a CSR of the mesh graph, an index from each element entry to its position) and appends one triplet per
  nonzero: about 340 per element for TET10, 3-4 times fewer. A system matrix that keeps its pattern between Jacobians
  (no `setFromTriplets` each time) is a system-level change and an issue of its own.
- **Dense solvers** are useless beyond a few thousand coordinates; the object is meant for `EigenSparse` or Pardiso.

## 3. Kinematics and element formulas

Total Lagrangian, on reference positions $\Xv_i$ (the NodePoint reference coordinates) and displacements $\uv_i$
(the NodePoint coordinates), shape functions $N_i(\xi,\eta,\zeta)$, $\xv = \sum_i N_i (\Xv_i + \uv_i)$:

- deformation gradient $\Fm = \sum_i \xv_i \otimes \nabla_X N_i$, $J = \det \Fm$;
- Green-Lagrange strain $\Em = \frac{1}{2}(\Fm\tp\Fm - \Im)$, right Cauchy-Green tensor $\Cm = \Fm\tp \Fm$;
- second Piola-Kirchhoff stress $\Sm = \partial\psi/\partial\Em$ from the material;
- Cauchy stress $\sigmav = J^{-1}\Fm\Sm\Fm\tp$, Euler-Almansi strain $\mathbf{e} = \frac{1}{2}(\Im - \Fm^{-\mathrm{T}}\Fm^{-1})$, both
  in global coordinates (the outputs `Stress` and `Strain`);
- internal forces $\fv_i = \int_{V_0} \Fm\,\Sm\,\nabla_X N_i \,dV$, on the left-hand side;
- tangent $\Km_{ij} = \int_{V_0} \left( \nabla_X N_i\tp \Sm\, \nabla_X N_j\,\Im + \Bm_i\tp \mathbb{D}\, \Bm_j \right) dV$,
  with $\Bm_i$ the 6 x 3 operator of $\delta\Em$ (it contains $\Fm$) and $\mathbb{D} = \partial \Sm/\partial \Em$ in
  Voigt form (xx, yy, zz, yz, xz, xy, the order of `postProcessingModes`);
- mass matrix $\Mm_{ij} = \int_{V_0} \rho N_i N_j \,dV\, \Im$, constant;
- kinetic energy $\frac{1}{2}\dot\qv\tp\Mm\dot\qv$, strain energy $\int_{V_0}\psi\,dV$ (`PotentialEnergy`).

$\nabla_X N_i$ and $w_g \det \Jm_0$ are constant per integration point and computed at `Assemble`: TET4 13 numbers per
element, TET10 with 4 points 124 numbers, $10^5$ elements 100 MB. Recomputing them on the fly is the alternative if
memory counts more than time.

**Shape functions and integration.**

| | TET4 | TET10 |
|---|---|---|
| shape functions | barycentric $L_0..L_3$ | $L_k(2L_k-1)$ at the corners, $4L_kL_l$ at the mid nodes, Abaqus C3D10 order (`FEM.py:3247`) |
| $\Fm$ | constant | linear |
| stiffness, forces | 1 point, exact | 4 points (degree 2) by default: exact for the linear stiffness, as Abaqus C3D10; the nonlinear integrand (degree 4 for St. Venant-Kirchhoff) is under-integrated, which is the standard; 5, 11 or 14 points by `numberOfIntegrationPoints` |
| consistent mass | closed form $\rho V/20\,(1+\delta_{ij})$ (as the prototype) | degree 4: closed form or a 14-point rule, once |
| lumped mass | $\rho V/4$ per node | HRZ: the diagonal of the consistent matrix scaled to the element mass, $\rho V/36$ per corner, $4\rho V/27$ per mid node (row sums give zero corner masses and are unusable) |

**Locking of TET4**: constant strain per element; it locks in bending (a slender cantilever needs several elements
through the thickness and still converges slowly) and with $\nu \to 0.5$. TET10 is the element for bending and for
quantitative stresses; TET4 is for stiff parts, contact bodies and large meshes from automatic meshers. No remedy for
TET4 bending is proposed (no enhanced strains); incompressibility is Section 6.4.

**Lumped mass** gives a diagonal mass matrix: cheap explicit integration (the explicit solvers invert the mass matrix
of each body) with a step limited by the smallest element, $h < L_{min}/c$, $c = \sqrt{E/\rho}$ (up to the Poisson
factor).

## 4. Materials

### 4.1 The material item

Both objects take a `materialNumber`: a material item, the sixth item category, designed in
[materials.md](materials.md) - a material type named by its solid law (`MaterialSolidBasic`, ...) with the other
groups as its parameters. One material per object. From it the elements use:

- the density (mass matrix, mass-proportional loads);
- the solid law, given by the material type: $\Sm$ and $\mathbb{D}$ for a deformation gradient, and the strain energy
  density - St. Venant-Kirchhoff (`MaterialSolidBasic`), compressible Neo-Hooke, Mooney-Rivlin, a symbolic user law;
- the inelastic laws with their number of history variables per point: J2 plasticity, generalized Maxwell;
- damping (Rayleigh and Kelvin-Voigt, Section 6.1);
- the thermal expansion and the reference temperature (`thermalExpansion`, Section 6.2).

The object refuses a material without a solid law at `Assemble`, with the object and the material named. The element
calls the material once per integration point (one virtual call, negligible against the work at the point, Section 8).

### 4.2 History variables: plasticity, viscoelasticity

A law with history (plastic strain and hardening, the internal stresses of Maxwell branches) needs per integration
point values that belong to the **accepted** state, not to the Newton iterate:

- The history is held in **one NodeGenericData per element** (D18): the single element takes `dataNodeNumber`, the
  mesh object a list `dataNodeNumbers` aligned with its elements (empty for a material without history), and a view
  takes the data node of its element. A data node has nPoints x nHistory data coordinates; nHistory depends on the
  material - the sum over its active laws with history: plastic strain and hardening, the branches of a Maxwell law,
  damage, ... - and is given by the material (`MaterialNumberOfHistoryVariables`, materials.md §4). `Assemble` checks
  the size of each data node against it, as ObjectContactCoordinate checks its data node
  (`src/System/checkPreAssembleConsistenciesObjects.cpp:664`); the helpers create the data nodes in that size from the
  material.
- The residual reads the history of the **start of the step** (the data node in `ConfigurationType::StartOfStep`),
  performs the local update (the return mapping) and uses the resulting stress and its consistent tangent. Nothing is
  written during Newton, so the residual stays a pure function of the coordinates, safe in the threads.
- `PostNewtonStepBody` (#3195) repeats the local update once with the converged coordinates and writes the updated
  history into the current data coordinates, returning error 0: the nonlinearity is inside the residual, no
  discontinuous iteration is needed.
- A rejected step restores the whole state, data coordinates included (`CSolverBase.cpp:1001`); the next step starts
  from `startOfStepState` again. The history appears in the solution file (`exportDataCoordinates`), in
  `mbs.systemData.GetSystemState` and in the save/restore of the coupled systems (coupledSystems.md §3).

First laws with history: J2 plasticity with linear isotropic hardening, additive in the Green-Lagrange strain
($\Em = \Em_e + \Em_p$; 7 values per point: $\Em_p$ and $\alpha$), valid for small strains with large rotations,
which is the multibody case; multiplicative finite-strain plasticity ($\Fm = \Fm_e\Fm_p$) later if needed.
Viscoelasticity: generalized Maxwell in $\Sm$ with the recursive update of the internal stresses, 6 values per branch
and point.

## 5. The item interfaces

The parameters both objects share, with the same names and meaning:

| parameter | type | meaning |
|---|---|---|
| `materialNumber` | MaterialIndex | Section 4.1 |
| `numberOfIntegrationPoints` | Index | 0: the default (1 for TET4, 4 for TET10) |
| `lumpedMass` | Bool | False: consistent |
| `numericalJacobian` | Bool | False; True: each element differentiated by central differences inside the object - not the system differentiating the whole object, which would cost nODE2 residuals of the mesh |
| `linearKinematics` | Bool | False; True: $\Em = \mathrm{sym}(\nabla_X\uv)$, $\Sm$ linear - the linear limit for validation and RG22.2 |
| `temperature` | Vector | prescribed nodal temperatures (Section 6.2); empty: the reference temperature of the material |
| `initialStress` | Matrix (mesh), Vector (element) | the initial stress $\mathbf{S}_0$ at the integration points, 6 values (Voigt) per point (Section 6.3); empty: none |

`ObjectSolidFEM` in addition:

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | the NodePoint nodes; mesh node i is `nodeNumbers[i]`, the order of `fem.nodes['Position']` |
| `elementNodes` | MatrixI | one element per row, mesh node indices: 4 columns TET4, 10 columns TET10 |
| `dataNodeNumbers` | ArrayNodeIndex | one NodeGenericData per element, aligned with `elementNodes`; empty if the material has no history (D18) |
| `requireContiguous` | Bool | False; True: refuse data nodes that are not consecutive, which the batched path needs (D19, Section 11) |
| visualization | `triangleMesh` (3 or 6 columns), `showNodes`, `color` | as VObjectGenericODE2 |

`ObjectSolidTetrahedron` in addition:

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | 4 or 10 NodePoint nodes, in the C3D4/C3D10 order |
| `activeElement` | Bool | True: part of the equations; False: a view (Section 2) |
| `dataNodeNumber` | NodeIndex | the data node of the element (D18); invalid if the material has no history |
| visualization | `show`, `color` | its faces |

**Output variables.**

- Both: `KineticEnergy`, `PotentialEnergy` (strain energy).
- `StrainLocal` / `StressLocal`: Green-Lagrange strain and second Piola-Kirchhoff stress, in the reference
  configuration, component -1 the Mises stress. This is the meaning `StressLocal` has for ObjectFFRFreducedOrder in its
  body frame, so the two are directly comparable (RG22.2).
- `Strain` / `Stress` (26/27, used for the first time): Euler-Almansi strain and Cauchy stress in global coordinates;
  component -1 the Mises stress of the Cauchy stress.
- The mesh at its nodes (`GetObjectOutputSuperElement`, `SensorSuperElement`, contour colors), additionally
  `Position`, `Displacement`, `Velocity`, `Acceleration`. Stresses and strains are evaluated from the displacements of
  each element at the node and averaged over the elements of the node. The plastic strain, which exists only at the
  integration points, is taken at the node from the linear field through the 4 points of TET10 (the value of the one
  point of TET4), not as the mean of the points, which gave too low values at a surface and a pattern of spots in a
  block mesh (#3596).
- The element at a local position (`GetObjectOutputBody`, `SensorBody`): the same quantities at that position, without
  averaging, plus `Position`, `Displacement`, `Velocity`.

**Python.**

- `FEMinterface.CreateSolidFEM(mbs, materialNumber, elementSet=None, lumpedMass=False, color=...)` adds the NodePoint
  nodes (or takes existing ones, for several element sets on shared nodes), the object and its surface
  `triangleMesh` (Trigs6 for TET10), and returns `[objectNumber, nodeList]`, as
  `CreateNonlinearFEMObjectGenericODE2NGsolve` does.
- `CreateSolidTetrahedraFromFEM(mbs, objectSolidFEM, elements=None, point=None, activeElement=False)` reads an
  `ObjectSolidFEM` and adds single elements on its nodes with its parameters: views (`activeElement=False`) where a
  sensor or marker is needed, or the whole mesh as active elements, which makes a test of the mesh against the
  elements a few lines; `point` takes the element containing a reference point. The parameters are copied once; the
  objects stay independent.

## 6. Extensions

### 6.1 Damping

From the damping group of the material:

- Mass-proportional (Rayleigh $\alpha$): $\alpha\Mm\dot\qv$. It damps rigid-body motion too, which is acceptable for
  supported parts only; the description says so.
- Stiffness-proportional, objective (Kelvin-Voigt, Rayleigh $\beta$): a viscous stress
  $\Sm_v = \beta\,\mathbb{D}_0 : \dot\Em$, $\dot\Em = \mathrm{sym}(\Fm\tp\dot\Fm)$, with $\mathbb{D}_0$ the linear
  elasticity tensor; zero for rigid motion. Its Jacobian has the velocity part $\beta\int \Bm\tp\mathbb{D}_0\Bm\,dV$
  (factor `factorODE2_t`) and a geometric part from $\Bm(\Fm)$, as in the thin plate (`CObjectANCFThinPlate.cpp:2087`).
- Viscoelastic laws (Section 4.2) for frequency-dependent damping.

### 6.2 Thermo-mechanics

1. **Prescribed temperature** (RG22.1): nodal temperatures as the parameter `temperature`, changed in a
   `preStepUserFunction` for a history in time. The thermal stretch $\Fm = \Fm_e \Fm_\theta$,
   $\Fm_\theta = (1+\alpha_T(T-T_0))\Im$, so the material sees $\Fm_e$; $\alpha_T$ and $T_0$ from the material. ODE2
   only, no new coordinates.
2. **Temperature as unknowns** (an issue of its own): a NodeGenericODE1 with one coordinate per mesh node (corner nodes
   for TET10 or all nodes), the heat equation $\rho c\,\dot T = \nabla\cdot(k\nabla T) + Q$ in the reference
   configuration as ODE1 rows of the object: capacity and conduction matrices from the same shape functions and
   integration points; the coupling Jacobians ODE2-ODE1 (`ComputeJacobianODE2_ODE1`) and ODE1-ODE2. Thermoelastic
   heating ($-T\,\beta_T\,\mathrm{tr}\,\dot\Em$) and plastic dissipation as sources. The thermal and the mechanical time
   scales differ by orders of magnitude; the coupled systems of RG5.10 (one subsystem thermal with a large step) are the
   alternative to one monolithic system. It makes the object the first body with ODE2 and ODE1 coordinates.
3. Convection and radiation on surface faces, as surface loads (Section 6.5).

The same route serves a piezoelectric solid later (the electric potential as nodal unknowns, the coupling from the
material). A field in space - an electromagnetic field around moving bodies - is not part of the solid: it is a field
formulation of its own that interacts with the bodies through a mapping (search tree), decision D2.

### 6.3 Initial stress and prestress

- An initial deformed state: the NodePoint initial coordinates (exists).
- A stress-free configuration different from the mesh (shrink fit, assembly prestress): $\Fm = \Fm_e\Fm_0$ with
  $\Fm_0$ per integration point, or an initial stress $\Sm_0$ per integration point added to $\Sm$; both as data per
  point, given by the user or computed by a static solution of another model.

**Evaluation (RG22.1.9.2, 2026-11-18).** The questions of the maintainer: $\mathbf{S}_0$ or $\mathbf{F}_0$, how to
give it without much data or memory, user functions in global reference coordinates, what FEM codes do, centrifugal
fields, and whether the term could come through markers as a load.

*Three ways to a prestressed body, and which question each answers.*

1. The prestress results from loads the model can apply - bolt preload, a press fit modelled by contact, centrifugal
   load, gravity: a static solution of the same model, then the dynamics from it. This exists and is exact: the
   stress belongs to the deformation; nothing new is needed. It is the first answer to recommend in the documentation.
2. The stress-free shape differs from the mesh by a known strain - shrink fit, thermal or growth strains: an
   eigenstrain. The isotropic case exists as the thermal stretch $(1 + \alpha_T(T - T_0))\mathbf{I}$ (Section 6.2):
   a shrink fit is a prescribed temperature difference. A general $\mathbf{F}_0$ per point extends it to anisotropic
   eigenstrains.
3. The stress is known but not the deformation that caused it - measured or computed residual stresses (welding,
   forming, casting), geostatic stresses, the result of another code: the initial stress $\mathbf{S}_0$.

*$\mathbf{S}_0$ or $\mathbf{F}_0$.* $\mathbf{S}_0$ is what the codes offer and what users have (Abaqus
`*INITIAL CONDITIONS, TYPE=STRESS`, Ansys `INISTATE`, LS-DYNA `*INITIAL_STRESS_SOLID`, CalculiX the same keyword as
Abaqus); $\mathbf{F}_0$ is rarely known and its stress depends on the material law. Recommendation: $\mathbf{S}_0$,
and $\mathbf{F}_0$ only if a case needs an anisotropic eigenstrain - it would be a second parameter of the same form,
going through the elastic part like the thermal stretch.

*The formulation.* Total Lagrangian: $\mathbf{S}_0$ is a second Piola-Kirchhoff stress in the reference configuration,
which for the mesh equals the Cauchy stress given in global coordinates of the reference configuration, since
$\mathbf{F} = \mathbf{I}$ there. At each point
$\mathbf{S} = \mathbf{S}_{law}(\mathbf{E}) + \mathbf{S}_0$, $\mathbb{D}$ unchanged; the internal forces
$\int_{V_0}\mathbf{F}\mathbf{S}\nabla_X N_i\,dV$ and the geometric stiffness
$\int_{V_0}\nabla_X N_i^{\mathrm{T}}\mathbf{S}\nabla_X N_j\,dV\,\mathbf{I}$ take it without a change of the code -
the geometric stiffness of $\mathbf{S}_0$ is the stress stiffening of a prestressed part, which the codes provide
by a static step before a modal analysis. The strain energy becomes $\psi(\mathbf{E}) + \mathbf{S}_0:\mathbf{E}$,
so that `PotentialEnergy` stays the potential of the forces. A rigid rotation leaves $\mathbf{S}_0$ in the material
frame, as it must: the prestress of a spinning disc turns with the disc. Then:

- J2 plasticity: the trial stress is $\mathbb{D}_0(\mathbf{E} - \mathbf{E}_p) + \mathbf{S}_0$, so that the yield
  limit sees the residual stress - the purpose of a residual stress in a forming or welding model. It enters
  `ReturnMappingJ2`, not after it (`SolidTetrahedronKernel.h`); a hydrostatic $\mathbf{S}_0$ does not change the yield.
- Maxwell viscoelasticity: $\mathbf{S}_0$ adds to the elastic, long-term part; it does not relax.
- Thermal stretch, mean dilatation, linear kinematics: added after the law, as above.
- The outputs `StressLocal`, `Stress` and the contour plot include $\mathbf{S}_0$.

*Equilibrium.* An $\mathbf{S}_0$ that is not in equilibrium with the boundary - any non-zero traction
$\mathbf{S}_0\mathbf{n}$ on a free surface, any non-zero divergence - makes the body move at once, which a dynamic
simulation shows as a jump. The codes handle it by a first static step (Abaqus `*GEOSTATIC`) in which the body
deforms to equilibrium. The same in Exudyn: `SolveStatic` first, then the dynamics; the documentation and the
example say so. The element does not correct $\mathbf{S}_0$.

*The data and its memory.* The codes store $\mathbf{S}_0$ per integration point - also when it is given per element
- because that is what the element reads. Recommendation, one stored form:

- `ObjectSolidFEM`: a parameter `initialStress`, a matrix with 6 columns (Voigt: xx, yy, zz, yz, xz, xy), one row per
  integration point of the elements in their order (row $n_{points}\,e + g$); empty by default.
- `ObjectSolidTetrahedron`: a vector of $6 n_{points}$ values; empty by default.
- Memory if empty: the empty matrix or vector of the parameter, a few tens of bytes per object - once per mesh for
  `ObjectSolidFEM`, once per element for the single element, which is not meant for large meshes; nothing per point.
  The element tests one size; no time is lost without it. With it: 48 bytes per point, for TET10 with 4 points
  192 bytes per element, 19 MB for $10^5$ elements - less than the precomputed gradients of Section 3.
- Other forms - constant per element, a nodal field interpolated by the shape functions (the form of `temperature`),
  a function of the position - would need either a flag of the form or a guess by the size, which is ambiguous when
  sizes coincide. They are Python helpers that write the one stored form.

*User functions.* A Python function called at the points during the simulation costs a call per point and residual,
which is far too slow for a mesh, and $\mathbf{S}_0$ does not change with time. The codes evaluate their user
routine once, at the start, with the coordinates of the point (Abaqus `SIGINI(SIGMA, COORDS, ...)`, CalculiX
`sigini`). The same here, in Python: `FEMinterface` (or a helper of `exudyn.FEM`) gets the reference positions of the
integration points of a mesh - in global reference coordinates - and a function `S0(position, element)` returns the
6 values (or a 3 x 3 matrix) at each; the helper writes the matrix. A circumferential stress of a ring or disc is
then a few lines: the cylinder basis at the point and $\sigma_\varphi\,\mathbf{e}_\varphi\otimes\mathbf{e}_\varphi$.
Helpers of the same kind: a constant $\mathbf{S}_0$, and $\mathbf{S}_0$ from the stresses of another Exudyn model at
its integration points (which needs an access to the stresses at the points, not the averaged nodal values - a
function of the object, part of the step). A change in time, if ever needed, goes through a `preStepUserFunction`
that sets the parameter, as for `temperature`.

*Through markers, as a load?* Not recommended. The term $\int_{V_0}\mathbf{F}\mathbf{S}_0\nabla_X N_i\,dV$ depends on
$\mathbf{F}$, so on the coordinates of the element: a load would have to repeat the element's integration, would
give no geometric stiffness (a load on a marker does not provide the derivative of the element's strain by its
coordinates, so Newton converges slowly and the stress stiffening is missing in the eigenvalues), and as a constant force vector $\int\mathbf{B}_0^{\mathrm{T}}\mathbf{S}_0\,dV$
it is right only in linear kinematics and wrong under large rotation, where it does not turn with the body. Inside
the element it is one addition at each point, consistent with the analytic Jacobian.

*Centrifugal and other force fields.* They are loads, not part of $\mathbf{S}_0$ - in the codes a load type (Abaqus
`*DLOAD` `CENTRIF`, Ansys `OMEGA`); the prestress follows from them by the static step of way 1. In a multibody model
that rotates the body, they come from the inertia and need nothing. They are needed for a body modelled in a
rotating frame - rotordynamics on a non-rotating mesh, a static prestress of a rotor. The force
$\rho\,\omega^2 \mathbf{P}(\mathbf{x} - \mathbf{x}_A)$, $\mathbf{P}$ the projection normal to the axis, is linear in
the current position, so $\mathbf{f}_c = \omega^2 (\mathbf{I}_n\otimes\mathbf{P})\,\mathbf{M}\,(\mathbf{X} + \mathbf{q} - \mathbf{x}_A)$
with the consistent mass matrix of the object (per node, $\mathbf{P}$ acting on the 3 components), and its Jacobian
$-\omega^2(\mathbf{I}_n\otimes\mathbf{P})\mathbf{M}$ is the spin softening. A `LoadMassProportional` gives only a
constant field (`MarkerBodyMass`, the mass-weighted Jacobian). Recommendation: a separate issue for a centrifugal
field of the solids (axis point, axis, angular velocity), in the object, with its Jacobian; Coriolis forces belong to
the dynamics in a rotating frame and to the floating frame of RG22.2, not to this. Superseded (maintainer
2026-11-18): the centrifugal field becomes a built-in case of the distributed load of Section 6.7.

*Implemented (2026-11-18, #3597)* as recommended: `initialStress` of both objects, `mbs.GetObjectOutputIntegrationPoints`, `InitialStressFromFunction`, test model `solidInitialStressTest.py`. An open ring with a hoop stress showed that the stress-free state of the eigenstrain $-\mathbb{D}_0^{-1}\mathbf{S}_0$ is not the ring scaled by $-\sigma/E$: the radial strain $
u\sigma/E$ makes the radius grow by $
u\sigma/E$ while the hoop strain is $-\sigma/E$ and the gap opens.

*Recommended scope of RG22.1.9.2.* The parameter `initialStress` of both objects as above, in the return mapping of
J2; the energy; the outputs; the Python helpers (constant, function of the reference position, from another model);
a test model: a free cube with a constant $\mathbf{S}_0$ that `SolveStatic` relaxes to the strain
$\mathbf{E} = -\mathbb{D}_0^{-1}\mathbf{S}_0$ (linear) and zero total stress; a clamped bar with an axial
$\mathbf{S}_0$ whose first bending eigenfrequency rises by the stress stiffening as the string formula predicts; a
ring with a circumferential $\mathbf{S}_0$ from the function helper; J2 with a residual stress yielding earlier. Not
in it: $\mathbf{F}_0$, the centrifugal field (an issue of its own), a Python user function during the simulation.

### 6.4 Incompressibility

TET4 and TET10 with displacements only lock for $\nu \to 0.5$; TET10 is usable up to about $\nu = 0.45$. For rubber
($\nu \ge 0.49$): TET10 with an element-constant pressure (mean dilatation: $J$ replaced by its element mean in the
volumetric part of $\psi$, the pressure condensed per element - no new coordinates). Pressure as algebraic coordinates
(mixed $u$-$p$) is not proposed: it makes the system a saddle point and needs AE coordinates for every element.

### 6.5 Loads and contact

- Point loads and supports: `MarkerNodePosition` on the NodePoint (exists); inside an element: `MarkerBodyPosition` on
  a view (Section 2); interfaces: `MarkerSuperElementPosition`, `MarkerSuperElementRigid` with the node sets and
  weights of `FEMinterface` (`GetNodeWeightsFromSurfaceAreas`).
- Gravity: `LoadMassProportional` on the object.
- **Surface loads** (also for plates; beams get a line load on `Marker::BodyLine` the same way). The reserved types
  `Marker::BodySurface` (a traction vector over a surface, access function `DisplacementSurfaceIntegral_q`) and
  `BodySurfaceNormal` (a pressure on the normal, `DisplacementSurfaceNormalIntegral_q`) differ only by the normal in the
  integrand, so one marker provides both, on one face integration:
  - `MarkerBodySurface`, a marker on a body with a list of faces: triangles of 3 or 6 local node indices for the mesh
    object, face numbers for a single element, the upper or lower surface for a plate. The body provides the face
    geometry (positions and their derivatives at the face integration points); the integration, the normal and the
    load stiffness are in the marker, shared by all bodies.
  - `LoadSurfacePressure` with a scalar `load`, a `loadUserFunction` of time and `followerLoad` (True: the current
    normal; False: the reference normal); later `LoadSurfaceTraction` with a vector.
  - The Jacobian: a load is differentiated numerically by the coordinates of its marker today
    (`CSystem::JacobianODE2Loads`), one evaluation of the whole face list per coordinate - too much for thousands of
    faces. The marker gives the load stiffness (non-symmetric for a follower pressure) analytically; the numerical path
    stays for the other loads.
- Volume loads besides `LoadMassProportional` (`Marker::BodyVolume`) are not part of RG22.1.
- **Contact**: spheres on the surface nodes with `GeneralContact.AddSphereWithMarker` and `MarkerNodePosition` work now
  (coarse, point-wise). Deformable triangles in GeneralContact (the surface `Trigs` of the object, moving with the
  nodes) are a GeneralContact extension and an issue of its own.

### 6.6 Surface pressure: the concept (RG22.1.11)

Maintainer 2026-11-17: a good concept first; it could also be done with the tetrahedral objects directly. The two ways:

**(A) Items** (D8, Section 6.5): `MarkerBodySurface` with a face list and `LoadSurfacePressure`.

- For: one mechanism for the mesh, the single element, later the plate and the beams; a load is ramped by the static
  load factor and has a `loadUserFunction` of time like every load; a load on faces of several objects is possible.
- Against: the system differentiates every load numerically by the coordinates of its marker
  (`CSystem::JacobianODE2Loads`): for a face list of $n_f$ faces on $n$ coordinates that is $n$ evaluations of all
  faces, $O(n_f\, n)$ - with #3532 restricted to the coordinates of the face nodes, still one evaluation of the whole
  list per coordinate. A pressure on 2000 faces of a mesh of 20000 coordinates would cost more than all elements
  together. (A) therefore needs a new interface - a load, through its marker, that gives its own Jacobian as
  triplets - and a branch in `JacobianODE2Loads`; the loads are also evaluated in one serial loop, not in the tasks of
  the mesh. Further a new access of a marker to the face geometry of a body (positions of the face nodes, their
  local coordinates).

**(B) In the objects**: the faces and the pressures are parameters of the object.

| parameter | object | meaning |
|---|---|---|
| `pressureFaces` | ObjectSolidFEM | MatrixI, one face per row: 3 mesh node numbers (flat) or 6 (curved, TET10), oriented so that $(\xv_1-\xv_0)\times(\xv_2-\xv_0)$ points out of the body, as `FEMinterface.GetSurfaceTriangles`/`GetSurfaceTriangles6` give them |
| `pressureFaces` | ObjectSolidTetrahedron | the local face numbers 0..3 of the element |
| `pressures` | both | one pressure per face, or one value for all faces; positive pressure pushes into the body |
| `followerPressure` | both | True (default): on the current face and normal; False: on the reference face, constant forces |

- The nodal forces of a face are $\fv_i = -\int_A p\, N_i\, \nv\, dA = -p \int N_i\, (\xv_{,\xi}\times\xv_{,\eta})\, d\xi\, d\eta$;
  for a flat 3-node face exactly $\fv_i = -\frac{p}{6}\,(\xv_1-\xv_0)\times(\xv_2-\xv_0)$ for each node, for the 6-node
  face by a 3- or 6-point rule. The follower stiffness follows from the derivative of the cross product by the nodal
  positions (skew matrices of the tangent vectors); it is non-symmetric for a single face and symmetric for a closed
  surface or fixed edges (a conservative pressure).
- The faces are computed in the same tasks as the elements (the face list divided like the element list, or blocks of
  faces appended to the tasks), the forces into the residual and the analytic stiffness into the triplets of the
  Jacobian: no change of the system, parallel, analytic from the start.
- Time and load factor: the pressures are a parameter, changed in time by a `PreStepUserFunction`
  (`mbs.SetObjectParameter`); the static solver's load factor scales them as it scales the loads, so that a static
  solve ramps a pressure like a force - stated in the description, because objects otherwise ignore the load factor.
  No Python user function per object (it would run inside the threads of the mesh).
- The kernel of the face integration (forces, follower stiffness, flat and curved faces) is written once in
  `SolidTetrahedronKernel.h`; (A) can reuse it later for plates and beams, without a second derivation.
- Not covered: a pressure on faces of several objects at once (one per object instead), an output of the resulting
  force of the pressure (the reaction of the supports gives it), drawing of the pressure.

**Recommendation**: (B) for RG22.1.11 - small, parallel and analytic, no new system interface; (A) stays as D8 for the
plate and the beams, built on the same face kernel, when they need surface loads.

**Decided** (maintainer 2026-11-17, implemented in #3559): (B) for ObjectSolidTetrahedron with `pressureFaces`,
`pressures`, `followerPressure`, scaled by the load factor of the static solver (`CSystemData::GetLoadFactor`). A
single tetrahedron with `activeElement=False` contributes only its pressure, so that tetrahedra on the surface carry
the pressure on a mesh computed by ObjectSolidFEM. The faces are those of Abaqus C3D4/C3D10 (S1..S4), numbered 0..3,
oriented outward by `SolidTetrahedron::FaceNodes`; the face kernel `FacePressureForces` integrates the 3-node face
with 1 point and the 6-node face with 6 points (degree 4), both exact. Not `MarkerBodySurface`: the name does not fit
the mesh objects and superelements. Tests: solidPressureTest.py (the cube in uniaxial stress exactly, the load factor
ramp, the mesh with inactive tetrahedra, the Cauchy stress $-p$ of the follower and $-p/\lambda^2$ of the reference
pressure on a free Neo-Hooke cube, the analytic against the numerical stiffness, a closed curved surface in
equilibrium).

**Plates and beams** (checked 2026-11-17 for RG22.1.11): a surface load is already possible with follower forces at
the integration points - `LoadForceVector(bodyFixed=True)` on a `MarkerBodyRigid` at each point, the force the
pressure times the weight of the point. At a large deflection the follower solution equals the solution under constant
forces pointing in the final directions to 1e-11 for ObjectANCFCable2D, ObjectBeamGeometricallyExact2D and
ObjectANCFThinPlate, and a small load gives $qL^4/(8EI)$; ObjectANCFBeam and ObjectBeamGeometricallyExact take
`MarkerBodyRigid` in the same way, ObjectANCFCable (3D) has no orientation and no follower force. Limits: the force is
per reference length or area, the loads are evaluated one by one and differentiated numerically. No step is needed now.

Tests: a cube face under pressure, linear, the stress $-p$ exactly; a thick-walled cylinder or sphere under internal
pressure against the Lamé solution (TET10, curved faces); follower against reference pressure on a cantilever bent by
a large angle; the analytic Jacobian of the faces against the numerical one; the static ramp with the load factor.

### 6.7 Distributed loads of the position: the concept (RG22.1.23)

Maintainer 2026-11-18: a load `LoadDistributed` whose field depends on the reference or the current position - a
centrifugal field, a magnetic field, any field in space -, valuable for many kinds of bodies; symbolic user functions
are fast enough and cover the standard cases; the elements (tetrahedra, beams, ...) decide at which points they
evaluate it, passing the reference or current global position and the density to the function; the centrifugal
function offered by `exudyn.FEM` or internally; open: how to pass parameters to such a function.

*What exists and why it does not suffice.* A load acts on a marker as one vector: the system multiplies it with the
Jacobian of the marker. `LoadMassProportional` on `MarkerBodyMass` uses the constant mass-weighted Jacobian
$\int_{V_0}\rho\,\mathbf{N}\,dV$, which is exact for a constant acceleration field (gravity) and for nothing else. A field
of the position has no single vector: its generalized force is an integral over the body,

$$
  \mathbf{Q} = \int_{V_0} \mathbf{N}^{\mathrm{T}}\,\mathbf{b}(t, \mathbf{x}, \mathbf{X}, \dot{\mathbf{x}}, \rho)\,dV_0 ,
  \qquad
  \frac{\partial\mathbf{Q}}{\partial\mathbf{q}} = \int_{V_0} \mathbf{N}^{\mathrm{T}}\,\frac{\partial\mathbf{b}}{\partial\mathbf{x}}\,\mathbf{N}\,dV_0 ,
$$

with $\mathbf{b}$ the force per reference volume, $\mathbf{x}$ and $\mathbf{X}$ the current and the reference
position of a point, $\dot{\mathbf{x}}$ its velocity (for Coriolis and eddy-current forces, with the derivative by the
velocities as a damping matrix), $\rho$ the density. Only the body knows its points, its shape functions and its
density, so the body evaluates the field.

*The proposal.*

1. **`LoadDistributed`**, a load item with `markerNumber` (a `MarkerBodyMass` - it names the body and is already the
   marker of the mass-proportional load), `fieldType`, `parameters` (a vector), `loadUserFunction` and
   `loadJacobianUserFunction` (optional), `densityWeighted`. Its field is:
   - `Acceleration`: $\mathbf{b} = \rho\,\mathbf{a}$, `parameters` = $\mathbf{a}$ - the existing case, for completeness;
   - `Centrifugal`: $\mathbf{b} = \rho\,\omega^2\,\mathbf{P}(\mathbf{x} - \mathbf{x}_A)$, $\mathbf{P} = \mathbf{I} -
     \mathbf{e}\mathbf{e}^{\mathrm{T}}$, `parameters` = $[\mathbf{x}_A, \mathbf{e}, \omega]$; built in, with its
     analytic Jacobian $\rho\,\omega^2\mathbf{P}$ - the spin softening;
   - `UserFunction`: $\mathbf{b}$ = `loadUserFunction(mbs, t, itemNumber, position, referencePosition, velocity, density, parameters)`,
     a 3-vector per reference volume; with `densityWeighted` the function returns an acceleration and the body
     multiplies by $\rho$.
   The static solver scales it with its load factor, as every load.
2. **The interface between load and body**: a new access function of the bodies,
   `ComputeDistributedLoad(field, Q, jacobianX, jacobianV)` - the body loops over its points, asks the field for
   $\mathbf{b}$ (and its derivatives if the Jacobian is wanted) and integrates. The marker requests the access type
   `DistributedLoad`; a body that does not provide it is refused at `Assemble`, by the rule of the requested and the
   provided access types that the other loads use (`CSystem.cpp:292-355`). This is the "improved marker interface": the
   marker passes the body and the system adds $\mathbf{Q}$ at the coordinates of the body, instead of a vector times a
   Jacobian. The Jacobian goes into the system Jacobian as the loads on a superelement marker do (RG22.1.12).
3. **The points, chosen by the body**:
   - solid tetrahedra: the points of the mass rule (14 for TET10, 4 for TET4), so that the fields linear in
     $\mathbf{x}$ (acceleration, centrifugal) are integrated exactly; the rule of the forces as an option for speed;
   - mass point: its point, $\mathbf{Q} = m\,\mathbf{b}/\rho$ (with `densityWeighted`, the acceleration times $m$);
   - rigid body: the acceleration and the centrifugal field exactly from the mass, the center of mass and the inertia
     (force $m\,\omega^2\mathbf{P}(\mathbf{x}_c - \mathbf{x}_A)$ and its torque, which needs the inertia tensor about
     $\mathbf{x}_c$); a user field at the center of mass, force only, said in the description;
   - beams (ANCF cable, ANCF beam, geometrically exact): their axial integration points, the field at the axis times
     the mass per length - the cross section enters only through $\rho A$;
   - meshes of nodes (`ObjectGenericODE2`, `ObjectFFRF`, `ObjectFFRFreducedOrder`): the nodes with their lumped masses;
     for the reduced model projected by the modes.
   Every body that implements the access function gets the load; the first ones are the solids, the mass point and
   the rigid body, then the beams.
4. **Built-in versus symbolic.** The standard fields are built in (C++, analytic Jacobian, no function call per
   point). A user function covers the rest: a Python function for trying out, a symbolic user function
   (`CreateSymbolicUserFunction`) for speed - it runs without the GIL, also in the parallel loops, and its derivative by
   the position comes from `EvaluateJacobian` of the recording (the one-pass derivative), so that the Jacobian of a
   symbolic field is exact without a second function. A Python field without `loadJacobianUserFunction` is
   differentiated numerically per point (6 calls), or left out of the Jacobian with a flag, at the price of slower
   Newton convergence.

*How to pass parameters.* Two ways, both recommended:

- the item's `parameters`, a vector passed to the function at each call: part of the model, stored with it, changed
  in time by `mbs.SetLoadParameter(load, 'parameters', ...)` in a `preStepUserFunction`, and several loads can share
  one function with different parameters;
- the named symbolic variables of the model (`esym.Real('omega', 10., scope=mbs)`, #3208), which a symbolic user
  function reads at its evaluation and the script changes by `SetValue`: for a value that several items share, as
  the angular velocity of a rotor that also drives a joint.

A constant written into the Python function is recorded as a number into a symbolic function and cannot be changed
afterwards, which is why one of the two ways is needed. `exudyn.FEM` (or `exudyn.physics`) can offer the symbolic
fields that are not built in - a dipole field, a field of a coil - as functions returning a recorded user function
for given names of parameters.

*Magnetic and other fields.* A force on a magnetized body is $\mathbf{b} = (\mathbf{M}\cdot\nabla)\mathbf{B}$, on a
conductor moving in a field $\mathbf{b} = \sigma(\dot{\mathbf{x}}\times\mathbf{B})\times\mathbf{B}$ (eddy-current
braking): both are force densities of the position and the velocity, which the interface carries; the material
constants come with `parameters`, as the materials have no magnetic group yet. A field that the bodies change - a
coupled electromagnetic field - is not a load but a field formulation of its own (decision D2, Section 6.2).

*Questions to the maintainer.*

1. One load type with `fieldType` (proposed), or one load type per built-in field (`LoadCentrifugal`, ...) and
   `LoadDistributed` only for the user field?
2. Force per volume as the result of the user function, with `densityWeighted` for an acceleration (proposed), or
   always an acceleration?
3. The velocity as an argument from the start (Coriolis, eddy currents), or later?
4. The rigid body with a user field: the force at the center of mass only (proposed), or a few points of a given
   rule (for example the corners of the box of its inertia)?
5. The Euler and Coriolis forces of a rotating frame ($-\rho\,\dot{\boldsymbol\omega}\times\mathbf{x}$,
   $-2\rho\,\boldsymbol\omega\times\dot{\mathbf{x}}$) as built-in parts of `Centrifugal` (a full "rotating frame" field),
   or left to the floating frame of RG22.2?
6. Which bodies first: the solids, the mass point and the rigid body (proposed), then the beams and the meshes?

*Recommendation.* One item `LoadDistributed` on `MarkerBodyMass` with the built-in `Acceleration` and `Centrifugal`
fields and a user field, the force per reference volume, the item's `parameters` passed to the function, the
velocity in the interface from the start; the body integrates at points it chooses, with the Jacobian from the
built-in derivative, the symbolic derivative or differences. A plan step of its own (RG22.x or in RG4 for the loads)
with an issue, after the decision; it replaces the separate centrifugal field of Section 6.3, whose formula stays the
built-in one.

## 7. Jacobian and parallelism

### 7.1 Analytic

The Jacobian is analytic (Section 3), with the material tangent from the material: closed form for the built-in laws,
the recorded Jacobian for a symbolic law, central differences of $\Sm(\Em)$ (6 evaluations per point) for a Python law.
Its cost for TET10 is about $3\cdot10^4$ operations per element; the element part does not depend on the material.
Two checks: `numericalJacobian = True` (60 element residuals per element) and, in a C++ test of one element,
`AutoDiff<30>` over the templated element residual.

### 7.2 A large mesh in the parallel loops

How the system evaluates in threads today ([internals/parallelRegions.md](../internals/parallelRegions.md)): the
residual is one parallel region over a task list of items (objects, loads, reaction forces, algebraic equations),
interleaved by size (`residualTaskOrder`); each task writes into the sparse vector of its thread
(`TemporaryComputationData`), and the merges sum them. The Jacobian and the mass matrix are regions over the objects.
A region inside a region is not supported (`TaskManager::JobIsRunning()`, `Threading.h:232`). One mesh object of
$10^5$ elements is one item - one task, run by one thread while the others wait.

The three ways:

| | A: the object opens its own region | B: submeshes as several objects | C: an object gives several tasks |
|---|---|---|---|
| how | `ParallelFor` over the elements inside the object's call, only if no region runs (the guard of ObjectKinematicTree, `CObjectKinematicTree.cpp:497`), serially otherwise | a Python helper splits the mesh into k `ObjectSolidFEM` on shared nodes, k of the order of the threads | `CObject::NumberOfTasks()` (default 1) and the residual, Jacobian and mass functions with a task index; the mesh object returns one task per block of elements (some hundred), the system puts them into its task lists like items |
| inside the combined residual region (#3494) | serial: the region already runs | parallel, as items | parallel, as items, interleaved with the rest |
| system change | none | none | the task lists count tasks instead of objects (residual, Jacobian, mass matrix); the default of one task keeps every other object as it is |
| the mesh as one item | yes | no: superelement markers and nodal averages end at a submesh border; k objects to handle | yes |
| buffers | one vector of the object's size per thread | the system's | the system's sparse vector per thread, with the LTG of the block |
| fits SIMD batches | yes | yes | yes: a block is a batch |

*Decided: C* (D15), before `ObjectSolidFEM` is written, since it sets the signatures of its functions. A is the
fallback of the first implementation if C is not ready: it costs little to remove. B is rejected for one mesh, but
stays the right way for several materials (several objects on shared nodes), which C handles as well. For the Jacobian
the blocks append their triplets into the fixed pattern of Section 2; per-thread values arrays or element coloring
are decided by measurement. The lower limits `multithreadedLowerLimit*` then count tasks, so that one large mesh
reaches them.

Single elements need nothing: they are items of the system loops.

**As built** (#3530, RG22.1.5): `CObject::NumberOfTasks`, `ComputeODE2LHSTask`, `ComputeJacobianODE2Task` and
`CObjectBody::ComputeMassMatrixTask`; the task lists and the loops in
[internals/parallelRegions.md](../internals/parallelRegions.md) §4. The Jacobian tasks append triplets; summing into
the fixed pattern is the object's (RG22.1.6).

## 8. Performance expectations

Estimates from operation counts, not measured; a sub-step measures them.

| | TET4, $10^5$ elements | TET10, $10^5$ elements |
|---|---|---|
| nodes, coordinates | about $2\cdot10^4$, $6\cdot10^4$ | about $1.4\cdot10^5$, $4.2\cdot10^5$ |
| residual, 1 thread | about 0.02 s | about 0.2 s |
| element Jacobians, 1 thread | about 0.1 s | about 1-2 s |
| nonzeros of the system Jacobian | about $2\cdot10^6$ | about $3.5\cdot10^7$ |
| sparse LU (EigenSparse / Pardiso) | seconds | tens of seconds and several GB: modified Newton, Pardiso |

So the realistic range of an implicit simulation with many steps is $10^4$ TET10 or $10^5$ TET4 elements in a mesh
object; the largest meshes are for static solutions or explicit integration with lumped mass, where only residuals are
computed. Single elements cost per element a CObject, a virtual call, a local vector and a dense block more: fine for
views and for models of up to some $10^3$ elements. Against `CreateNonlinearFEMObjectGenericODE2NGsolve`: no NGsolve at
run time, no Python per residual, threads, and the same markers.

## 9. Tests and validation

All as test models in `python/TestModels` (user features, below 2 s each), the large cases in
`python/PerformanceModels`:

1. **Patch test** (from `userTetrahedronTest.py`): the cube of six tetrahedra, uniaxial tension, the exact
   homogeneous solution $\Fm = \mathrm{diag}(a,b,b)$ for St. Venant-Kirchhoff and Neo-Hooke, TET4 and TET10 (mid nodes
   on the edges), to $10^{-10}$, as mesh and as single elements; the same cube with the user law reproducing the
   built-in one; Cauchy stress and Almansi strain against the closed form.
2. **Mesh and elements equal**: one mesh against the same mesh of active single elements - residual, Jacobian, mass
   matrix and a dynamic run to round-off; a view on a mesh gives the stress of the active element.
3. **Linear limit**: the tangent at $\qv = \mathbf{0}$ and the mass matrix against `blockC3D4`/`blockC3D10`
   (`_STIF1.mtx`, `_MASS1.mtx`) and `netgenTestMesh.npz`; with `linearKinematics` the static response against
   ObjectGenericODE2 with the FEMinterface stiffness. (To be checked: the mass integration of Abaqus C3D10.)
4. **Jacobian**: analytic against `numericalJacobian = True` at a deformed, stressed state, for each material law,
   with Kelvin-Voigt damping (velocity part), to $10^{-7}$ relative.
5. **Free block**: large rotation and translation of an unsupported block: zero strain energy for rigid motion (exact
   in the total Lagrangian), constant linear and angular momentum, energy drift of second order in the step size
   (trapezoidal rule, spectral radius 1).
6. **Cantilever**: a slender TET10 block ($\nu = 0$) with a tip load against ObjectANCFBeam and
   ObjectBeamGeometricallyExact, large deflection, within the mesh error (about 1 %).
7. **Eigenfrequencies**: the linearized system against `FEMinterface.ComputeEigenmodes` of the same mesh.
8. **History**: uniaxial loading-unloading with J2 plasticity against the analytic stress-strain curve; a forced step
   reduction (adaptive step) giving the same history as a run without it.
9. **Thermal strain**: a free block heated uniformly: the free expansion $\alpha_T\Delta T$ without stress; clamped,
   the stress $-E\alpha_T\Delta T/(1-2\nu)$.
10. **Reduced-order comparison** for RG22.2 (Section 9.1).

### 9.1 What RG22.2 needs from the tetrahedra

#3451: the Jacobian of the rotation of `MarkerSuperElementRigid` leaves out the tangent operator `TexpSO3` with
`useAlternativeApproach = False`, while the angular velocity applies it. It is analyzed by comparing the fully
nonlinear model with ObjectFFRFreducedOrder. The mesh object must provide:

- the **superelement interface** with the base-class marker sums (`InitializeMarkerInterface`, `GetMarkerLocal...`,
  `GetAccessFunctionSuperElement`), so the same marker code runs on both models;
- the **same mesh and node order** as the FEMinterface the reduced model is built from, so that node sets and weights
  (RBE2/RBE3 interfaces) are shared;
- the **linear limit equal to the FEMinterface matrices** (test 3), so that for small deformations the two models
  differ only by the modal truncation;
- the **analytic Jacobian**, so that the Newton convergence of the full model is quadratic and a slower convergence
  points at the marker; full Newton, the iteration counts with `useAlternativeApproach` True and False and with
  `numericalDifferentiation.forAE`;
- `StressLocal` at mesh nodes in the order of the `postProcessingModes`, and the energies.

On ObjectFFRFreducedOrder the marker rotation is relative to the floating frame and small, so `TexpSO3` is close to the
identity. On a superelement without a reference frame - the mesh object - the whole rotation of the interface goes
through the marker's rotation vector, which is a weighted, linearized rotation ("marker local rotation",
`definitions/itemDefsMarkers.py:1334`). The tetrahedra are therefore the case where #3451 matters most, and they will
also show the range of rotations for which `MarkerSuperElementRigid` on a frame-less superelement is valid. A rigid
interface that holds for large rotations (a best-fit rotation of the interface nodes) may follow from that analysis.

## 10. Decisions (maintainer 2026-11-15)

| # | decision |
|---|---|
| D1 | Both objects, independent of each other: the mesh object efficient in time and memory, the single element for each element as an item, with `activeElement` making it a view; the same formulas and parameter names, each object free in how it evaluates them (Section 2). |
| D2 | The scope of the objects is a deformable solid with mechanical and thermal fields, possibly piezoelectric coupling if it costs little; a field in space (electromagnetic) is a formulation of its own. Names: `ObjectSolidFEM` (the mesh), `ObjectSolidTetrahedron` (one element), later `ObjectSolidHexahedron`; `FEM` becomes a permitted abbreviation (CODING_STYLE.md §4, §5). |
| D3 | One material per object, given as a material item, the sixth item category; its design is [materials.md](materials.md). |
| D4 | Outputs: `StressLocal`/`StrainLocal` (second Piola-Kirchhoff, Green-Lagrange) and `Stress`/`Strain` (Cauchy, Almansi, global). |
| D5 | Analytic Jacobian with the material tangent; `AutoDiff` and `numericalJacobian` as checks. |
| D6 | History in data coordinates of a NodeGenericData: read at the start of the step, written in `PostNewtonStepBody`. |
| D7 | TET10 with 4 integration points by default, the number as a parameter; TET4 and TET10 in one element object, the type from the number of nodes. |
| D8 | Surface loads as items, also for plates and beams: `MarkerBodySurface` for both reserved surface types on one face integration, `LoadSurfacePressure` (follower), the load stiffness analytic from the marker (Section 6.5). |
| D9 | Temperature prescribed in RG22.1; the coupled heat equation as an issue of its own. |
| D10 | `linearKinematics` kept, in both objects. |
| D11 | An inactive body is skipped by the system everywhere it contributes, the mass matrix included (Section 2). |
| D12 | Views are not kept consistent with a mesh; a Python helper creates single elements from an `ObjectSolidFEM` (Section 5). |
| D13 | Volume loads other than `LoadMassProportional` are not part of RG22.1. |
| D14 | A view uses the data node of the mesh, as it uses its nodes. |
| D15 | The mesh in the parallel loops: an object gives the system several tasks (option C of Section 7.2); its own parallel region (A) is the fallback of a first implementation. |
| D16 | An inactive body reports its own energies and outputs; energy sums over the system skip inactive bodies. |
| D17 | Loads are not affected by `activeElement`: a load acts on the body it is added to; gravity goes either to the mesh or to its single elements, which is the user's choice as for any two items. |
| D18 | One data node per element, in both objects; its size from the material (Section 4.2). Consecutive numbers are required only in the efficient mode, not in general - connected meshes share nodes (D19). |
| D19 | The efficient mode is detected at `Assemble`: consecutive data nodes give the batched path, others the general one; `requireContiguous` (default False) refuses a numbering without the batched path (P5, Section 11). |

## 11. The efficient mode

The batched evaluation of Section 2 (a block of elements at once, SIMD) wants its data in contiguous blocks:
consecutive numbers of the data nodes, and of the mesh nodes for a gather without index lists. That is a requirement
of the efficient mode only (D18): connected meshes share nodes, so the nodes of the second mesh are not consecutive,
and the general mode addresses every node through the LTG. The mesh object detects at `Assemble` whether its data
nodes are consecutive and uses the batched path for the history then, the general path otherwise; the mesh nodes are
gathered through the LTG in both. The parameter `requireContiguous` (default False) refuses a numbering that does not
allow the batched path, for a user who wants to be sure of it (D19). Measured in RG22.1.6: whether the gather of the
mesh nodes costs enough to give them a contiguous path too.

No point is open.

## 12. Sub-steps

| proposal | content | depends on |
|---|---|---|
| RG22.1.1 | this note | - |
| RG22.1.2 | inactive bodies skipped by the system everywhere (D11, D16); a test model with an inactive rigid body and mass point | - |
| RG22.1.3 | NGsolve import with `meshOrder=2` stores `Tet10` in the C3D10 order; element sets per NGsolve material; FEMinterface test | - |
| RG22.1.4 | the element kernel (TET4, TET10, integration, mass, forces, analytic Jacobian, outputs) and `ObjectSolidTetrahedron` with `activeElement`; tests 1, 4, 5 | RG22.3.1, 1.2 |
| RG22.1.5 | objects with several tasks in the parallel loops (D15, option C) | - |
| RG22.1.6 | `ObjectSolidFEM`: the mesh, mass and Jacobian as triplets into the fixed pattern, superelement interface, nodal outputs, its tasks; `FEMinterface.CreateSolidFEM`, `CreateSolidTetrahedraFromFEM`; tests 2, 3, 6, 7; an example; performance model (block, $10^3$-$10^5$ elements), measured; explicit integration with lumped mass | 1.4, 1.5, 1.3 for NGsolve meshes only |
| RG22.1.7 | the symbolic user law, the Python law for experiments | 1.4, RG22.3.3 |
| RG22.1.8 | history data: J2 plasticity, generalized Maxwell; test 8 | 1.4, RG22.3.4 |
| RG22.1.9 | prescribed temperature with the thermal group of the material; test 9; initial stress | 1.4, RG22.3.2 |
| RG22.1.10 | mean dilatation for TET10 (near-incompressible) | 1.4 |
| RG22.1.11 | `MarkerBodySurface` and `LoadSurfacePressure` with the analytic load stiffness, on the mesh and the element (D8) | 1.6 |
| new issues | temperature as ODE1 unknowns (Section 6.2); deformable triangles in GeneralContact; a system matrix keeping its pattern; surface loads on the plate, line loads on beams | - |

RG22.2 can start after RG22.1.6. The material category is RG22.3 ([materials.md](materials.md) §8).

**RG22.1.4 as built** (2026-11-16, #3529): `ObjectSolidTetrahedron` in `src/ImplObjects/CObjectSolidTetrahedron.cpp`, the
solid laws as free functions on `CMaterial` in `src/System/CMaterialSolid.h` (St. Venant-Kirchhoff in closed form, the
hyperelastic laws through the derivatives of $\psi(I_1, I_2, I_3)$, one routine for $\Sm$ and $\mathbb{D}$). Different
from the sections above: the outputs at a local position are evaluated at the position, not extrapolated from the
integration points; the force integration takes 1, 4 or 5 points (11 and 14 later, if needed), the mass is integrated
with 4 (TET4) or 14 points (TET10, exact for straight edges); `temperature` and `dataNodeNumber` come with RG22.1.9 and
RG22.1.8. The shape functions, the rules and the strain operator are in a namespace of the .cpp, to be moved into a header
when `ObjectSolidFEM` (RG22.1.6) uses them. `MaterialIndex` is a parameter type of items, the output variables `Strain`
and `Stress` are no longer reserved.

**RG22.1.6 as built** (2026-11-16, #3531): `ObjectSolidFEM` in `src/ImplObjects/CObjectSolidFEM.cpp`; the element
formulas of both objects in `src/ImplObjects/SolidTetrahedronKernel.h`. Different from the sections above:

- the Jacobian and the mass matrix are appended as element triplets (900 per TET10), not summed into a fixed pattern:
  with the measured times below, the factorization costs 60-80 % of a step and the Jacobian 2-7 %, so the pattern waits
  for a measurement that shows the triplets matter;
- the strains and stresses at a mesh node are those of each element evaluated at the node, averaged over the elements of
  the node, not extrapolated from the integration points;
- no `temperature`, `dataNodeNumbers` and `requireContiguous` yet (RG22.1.8, RG22.1.9); one task per `elementsPerTask`
  elements (default 64), a parameter of the object;
- the elements compute with the nodal displacements, the coordinates of the nodes, not with differences of positions,
  which left a residual of round-off of 5e-8 of the weight of a steel block, above the tolerance of Newton's method;
- as a body the mesh has the position of its center of mass; `MarkerBodyMass` and `LoadMassProportional` act on it,
  `MarkerBodyPosition` and `MarkerBodyRigid` are refused (`OwnMarkersOnly` with `DisplacementMassIntegral_q`);
- `FEMinterface.CreateTetrahedralBlockMesh` makes a structured mesh without a mesher, for tests, examples and the
  performance model.

Tests 2, 3, 6 and 7 of section 9 in `solidFEMTest.py` and the example `solidFEMCantilever.py`: the mesh equal to the
single elements (residual, Jacobian, mass matrix, dynamic run: 0.0), the tangent at the reference configuration equal to
the Abaqus stiffness of blockC3D4/C3D10 to 1e-15, the mass to 5e-16 (C3D4: Abaqus gives the lumped mass) and 3e-15
(C3D10, consistent), the eigenfrequencies to 1e-12; 4 threads equal to 1; the cantilever of TET10 within 0.55 % of
ObjectBeamGeometricallyExact at a deflection of half the length. `perfSolidFEM.py`, 10 steps of the generalized-alpha
method, EigenSparse, Ryzen 9 9950X:

| | 1 thread | 8 threads |
|---|---:|---:|
| TET4, 24 000 elements, 14 883 coordinates: step / residuals / Jacobian | 2.58 s / 0.59 s / 0.125 s | 1.84 s / 0.10 s / 0.032 s |
| TET10, 3000 elements, 14 883 coordinates: step / residuals / Jacobian | 1.78 s / 0.29 s / 0.122 s | 1.06 s / 0.059 s / 0.035 s |

A residual of TET4 costs 0.8 µs per element, about the estimate of section 8. A load on a superelement marker of the
mesh is differentiated by all coordinates of the object (#3532).

**The prescribed temperature as built** (2026-11-16, #3533, RG22.1.9 with RG22.3.2): `temperature` of both objects, one
value per node or mesh node, interpolated at the integration points by the shape functions (a table per rule, computed
once). $\Fm = \vartheta\Fm_e$ as in section 6.2.1: $\Sm = \vartheta\,\Sm(\Fm_e)$, $\mathbb{D} = \mathbb{D}(\Fm_e)/\vartheta$, the
strain energy $\vartheta^3\psi(\Fm_e)$ per reference volume; with `linearKinematics` the strain minus
$(\vartheta - 1)\Im$. The Kelvin-Voigt damping stays on the total strain rate. `StrainLocal` and `Strain` are the total
strains. A changed temperature computes the reference data again (`ParametersHaveChanged`), which a temperature history
in a `preStepUserFunction` pays at each step; a cheaper path is left until it is measured. Test 9 of section 9 in
`solidThermalExpansionTest.py`: the free cube expands by $\alpha_T\Delta T$ to 3e-16, the clamped cube has the stress of
$\Fm_e = \Im/\vartheta$ in closed form to 1e-15 (St. Venant-Kirchhoff, Neo-Hooke, linear), a TET10 bar with a linear
temperature bends without stress to the exact deflection, the Jacobians with temperatures against central differences
1e-10. The initial stress of RG22.1.9 is open.
