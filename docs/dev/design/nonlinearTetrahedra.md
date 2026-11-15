# Geometrically nonlinear tetrahedra

A design note of revision2026c step RG22.1 (#3453). It covers linear (TET4) and quadratic (TET10) tetrahedra on
NodePoint coordinates, total Lagrangian, with the mass matrix, the internal forces and an analytic Jacobian, for meshes
imported through `FEMinterface` (NGsolve, Abaqus). There are two objects: a **mesh object** for computation and a
**single element** for access to one element. The note also covers what the elements take from the material items
([materials.md](materials.md)), the extensions (history variables, damping, thermo-mechanics, incompressibility,
prestress) and what the elements must provide for RG22.2 (#3451).

Nothing here is implemented. Section 10 lists the decisions taken (maintainer 2026-11-15), Section 11 the points still
open with recommendations, and Section 12 the proposed sub-steps.

## 1. What exists

| what | where | what it gives |
|---|---|---|
| a nonlinear TET4 as a user item | `python/TestModels/userTetrahedronTest.py` (#2988, #3104) | ObjectUserBody on four NodePoint, St. Venant-Kirchhoff, consistent mass, Python user functions; patch test (uniaxial tension, exact $\Fm = \mathrm{diag}(a,b,b)$) and the kinetic energy of a moving cube. **The prototype of the element formulas**; numerical Jacobian, one Python call per element. |
| a nonlinear mesh as one object | `FEMinterface.CreateNonlinearFEMObjectGenericODE2NGsolve` (`python/exudyn/FEM.py:3523`) | ObjectGenericODE2 on all NodePoint, St. Venant-Kirchhoff by an NGsolve `Variation`, force and Jacobian user functions calling `a.Apply` and `a.AssembleLinearization`; needs NGsolve at run time, Python per residual, a re-sorted CSR per Jacobian. A reference for the validation. |
| linear tetrahedra for postprocessing | `FEM.py:913` (`class Tet4`) | linearized strain and stress per element, for the FFRF postprocessing |
| meshes | `FEMinterface` (`FEM.py:1954`): `nodes['Position']`, `elements = [{'Name', 'Tet4' or 'Tet10': array}]`, `surface` with `Trigs` and `Trigs6`, `nodeSets` with weights, `elementSets`, sparse `massMatrix`/`stiffnessMatrix` | Abaqus C3D4/C3D10 (and C3D10H/MH/HS) import as `Tet4`/`Tet10` (`FEM.py:2300-2303`); the Tet10 mid nodes in the Abaqus order 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (`FEM.py:3247`, #2709). **NGsolve import stores only the 4 vertices as `Tet4`, also with `meshOrder=2`** (`FEM.py:2643-2651, 2685`): the Tet10 connectivity of an NGsolve mesh is missing. |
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

Meshes have $10^4$ to $10^5$ elements. Two objects serve two purposes, on the same element code:

| | `ObjectSolidFEM`: the mesh | `ObjectSolidTetrahedron`: one element |
|---|---|---|
| purpose | the computation: memory and time for large meshes | access to one element: a point inside it, its stress, a marker on it, a small model of a few elements |
| kind | SuperElement (derived from `CObjectSuperElement`, like ObjectGenericODE2) | FiniteElement (a body on 4 or 10 NodePoint, like the ANCF elements) |
| creation | one `AddObject` with an element matrix (nElements x 4 or 10), as `triangleMesh` is passed today | one `AddObject` per element |
| parallelism | the object is one task; it loops over its elements in a region of its own (Section 7.2) | free: the elements are items of the system loops (`CSystem.cpp:351-372`, `CSystemJacobians.cpp:433`) |
| Jacobian | triplets in global indices into a pattern fixed at `Assemble` (below) | a dense block (TET10: 30 x 30), appended |
| mass matrix | once at `Assemble`, kept as triplets (as ObjectGenericODE2 keeps `massMatrix`), constant | per element, constant |
| markers | `MarkerSuperElementPosition/Rigid` (inherited), `MarkerNodePosition` on a mesh node | `MarkerBodyPosition` at a local position, `MarkerBodyMass`, `MarkerNodePosition` |
| loads | `LoadMassProportional` (`DisplacementMassIntegral_q` from the constant $\int\rho N_i\,dV$); surface pressure on its faces (Section 6.5) | the same per element |
| outputs | mesh-node values, averaged over the elements of a node; energies | values at a local position (integration points extrapolated); energies |
| drawing | one `triangleMesh` of the surface (`fem.GetSurfaceTriangles`, `GetSurfaceTriangles6`) | its faces, or nothing (`show = False`) |
| history data | one NodeGenericData for the object | one NodeGenericData per element |
| RG22.2 | serves directly | - |

**The single element as a view.** `ObjectSolidTetrahedron` has a switch `activeElement` (as `activeConnector` of the
connectors). Inactive, it contributes nothing to the mass matrix, the residual and the Jacobian, but its output
variables, its markers, its sensors and its drawing work on the coordinates of its nodes. It is then a view of an
element of an `ObjectSolidFEM` on the same nodes:

- a sensor reads the stress at any point inside the mesh;
- a `MarkerBodyPosition` on it applies a point load or a connector inside an element, and its forces go to the nodes,
  which the mesh object owns;
- the mesh needs no markers and sensors of its own beyond the superelement ones.

The views are created only where they are needed (a Python helper takes an element set or the elements around a
point). Since the system skips an inactive object only in the residual and the Jacobian, the element returns a zero
mass matrix itself when inactive.

**One code for both.** The element formulas (Section 3), the integration rules, the material evaluation and the
history update are templated C++ functions on the number of nodes, in one header shared by both objects. The
parameters of integration, kinematics and material are the same names with the same meaning in both objects
(Section 5). TET4 and TET10 are one element object: the number of nodes decides the type, which keeps one page of
the reference manual and one set of parameters.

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
[materials.md](materials.md). One material per object. From it the elements use:

- the density (mass matrix, mass-proportional loads);
- the solid law: $\Sm$ and $\mathbb{D}$ for a deformation gradient, and the strain energy density - St. Venant-Kirchhoff,
  compressible Neo-Hooke, Mooney-Rivlin, a symbolic user law;
- the inelastic laws with their number of history variables per point: J2 plasticity, generalized Maxwell;
- damping (Rayleigh and Kelvin-Voigt, Section 6.1);
- the thermal expansion and the reference temperature (`thermal.expansion`, Section 6.2).

The object refuses a material without a solid law at `Assemble`, with the object and the material named. The element
calls the material once per integration point (one virtual call, negligible against the work at the point, Section 8).

### 4.2 History variables: plasticity, viscoelasticity

A law with history (plastic strain and hardening, the internal stresses of Maxwell branches) needs per integration
point values that belong to the **accepted** state, not to the Newton iterate:

- The object takes a `dataNodeNumber`: a NodeGenericData with nElements x nPoints x nHistory data coordinates, nHistory
  from the material, checked at `Assemble` as ObjectContactCoordinate checks its data node
  (`src/System/checkPreAssembleConsistenciesObjects.cpp:664`).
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
| `dataNodeNumber` | NodeIndex | invalid if the material has no history |
| `numericalJacobian` | Bool | False; True: each element differentiated by central differences inside the object - not the system differentiating the whole object, which would cost nODE2 residuals of the mesh |
| `linearKinematics` | Bool | False; True: $\Em = \mathrm{sym}(\nabla_X\uv)$, $\Sm$ linear - the linear limit for validation and RG22.2 |
| `temperature` | Vector | prescribed nodal temperatures (Section 6.2); empty: the reference temperature of the material |

`ObjectSolidFEM` in addition:

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | the NodePoint nodes; mesh node i is `nodeNumbers[i]`, the order of `fem.nodes['Position']` |
| `elementNodes` | MatrixI | one element per row, mesh node indices: 4 columns TET4, 10 columns TET10 |
| visualization | `triangleMesh` (3 or 6 columns), `showNodes`, `color` | as VObjectGenericODE2 |

`ObjectSolidTetrahedron` in addition:

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | 4 or 10 NodePoint nodes, in the C3D4/C3D10 order |
| `activeElement` | Bool | True: part of the equations; False: a view (Section 2) |
| visualization | `show`, `color` | its faces |

**Output variables.**

- Both: `KineticEnergy`, `PotentialEnergy` (strain energy).
- `StrainLocal` / `StressLocal`: Green-Lagrange strain and second Piola-Kirchhoff stress, in the reference
  configuration, component -1 the Mises stress. This is the meaning `StressLocal` has for ObjectFFRFreducedOrder in its
  body frame, so the two are directly comparable (RG22.2).
- `Strain` / `Stress` (26/27, used for the first time): Euler-Almansi strain and Cauchy stress in global coordinates;
  component -1 the Mises stress of the Cauchy stress.
- The mesh at its nodes (`GetObjectOutputSuperElement`, `SensorSuperElement`, contour colors), additionally
  `Position`, `Displacement`, `Velocity`, `Acceleration`. Stresses and strains are extrapolated from the integration
  points to the corners (TET10: the linear field of 4 points; mid nodes the mean of their edge) and averaged over the
  elements of the node.
- The element at a local position (`GetObjectOutputBody`, `SensorBody`): the same quantities, interpolated from the
  integration points without averaging, plus `Position`, `Displacement`, `Velocity`.

**Python.**

- `FEMinterface.CreateSolidFEM(mbs, materialNumber, elementSet=None, lumpedMass=False, color=...)` adds the NodePoint
  nodes (or takes existing ones, for several element sets on shared nodes), the object and its surface
  `triangleMesh` (Trigs6 for TET10), and returns `[objectNumber, nodeList]`, as
  `CreateNonlinearFEMObjectGenericODE2NGsolve` does.
- `FEMinterface.CreateSolidElements(mbs, solidFEM, elements=None, point=None, activeElement=False)` adds views (or
  active elements, for small models) with the parameters of the mesh object; `point` takes the element containing a
  reference point.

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
formulation of its own that interacts with the bodies through a mapping (search tree), see Section 11, O1.

### 6.3 Initial stress and prestress

- An initial deformed state: the NodePoint initial coordinates (exists).
- A stress-free configuration different from the mesh (shrink fit, assembly prestress): $\Fm = \Fm_e\Fm_0$ with
  $\Fm_0$ per integration point, or an initial stress $\Sm_0$ per integration point added to $\Sm$; both as data per
  point, given by the user or computed by a static solution of another model.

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
- **Surface pressure**: a load item, which the plates and beams need as well. It uses the reserved types: a marker on a
  surface of a body (`Marker::BodySurface`, `BodySurfaceNormal`) and a scalar pressure load on it, follower, on the
  current normal, with its load stiffness (non-symmetric) in the Jacobian. Its design is Section 11, O4.
- **Contact**: spheres on the surface nodes with `GeneralContact.AddSphereWithMarker` and `MarkerNodePosition` work now
  (coarse, point-wise). Deformable triangles in GeneralContact (the surface `Trigs` of the object, moving with the
  nodes) are a GeneralContact extension and an issue of its own.

## 7. Jacobian and parallelism

### 7.1 Analytic

The Jacobian is analytic (Section 3), with the material tangent from the material: closed form for the built-in laws,
the recorded Jacobian for a symbolic law, central differences of $\Sm(\Em)$ (6 evaluations per point) for a Python law.
Its cost for TET10 is about $3\cdot10^4$ operations per element; the element part does not depend on the material.
Two checks: `numericalJacobian = True` (60 element residuals per element) and, in a C++ test of one element,
`AutoDiff<30>` over the templated element residual.

### 7.2 The element loop of the mesh in threads

The task manager runs one region at a time (`TaskManager::CreateJob`, `src/Utilities/Threading.cpp:504`); a region
inside a region is not supported. A mesh object is one item of the object list, so the system loop over objects stays
serial for a model of a few mesh objects (below `multithreadedLowerLimitResiduals`,
[internals/parallelRegions.md](../internals/parallelRegions.md) §3, §7). The object then opens its own region over its
elements:

- only if `TaskManager::JobIsRunning()` is false (`Threading.h:232`, the guard ObjectKinematicTree uses,
  `CObjectKinematicTree.cpp:497`), serially otherwise - e.g. when a model has many mesh objects and the system loop is
  parallel, or inside the combined residual region of #3494;
- forces: one accumulation vector of the object's size per thread (TET10, $10^5$ elements: 0.45 M coordinates, 3.6 MB
  per thread), summed after the loop; element coloring (no two elements of a color share a node) is the alternative
  without the buffers and is kept for later;
- Jacobian: per thread the element blocks summed into the fixed pattern of Section 2, positions owned by color or by
  per-thread copies of the values array (pattern size x threads), decided by measurement;
- the object counts as one item for `multithreadedLowerLimit*`; its own limit is a number of elements (about 200).

Single elements need nothing: they are items of the system loops.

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
| D1 | Both objects: the mesh object for computation, the single element for access to one element, with `activeElement` making it a view; one element code and the same parameters in both (Section 2). |
| D2 | The scope of the objects is a deformable solid with mechanical and thermal fields, possibly piezoelectric coupling if it costs little; a field in space (electromagnetic) is a formulation of its own. The name follows from that (Section 11, O1). |
| D3 | One material per object, given as a material item, the sixth item category; its design is [materials.md](materials.md). |
| D4 | Outputs: `StressLocal`/`StrainLocal` (second Piola-Kirchhoff, Green-Lagrange) and `Stress`/`Strain` (Cauchy, Almansi, global). |
| D5 | Analytic Jacobian with the material tangent; `AutoDiff` and `numericalJacobian` as checks. |
| D6 | History in data coordinates of a NodeGenericData: read at the start of the step, written in `PostNewtonStepBody`. |
| D7 | TET10 with 4 integration points by default, the number as a parameter; TET4 and TET10 in one element object (Section 11, O2). |
| D8 | Surface pressure as a load item, which plates and beams use as well (Section 11, O4). |
| D9 | Temperature prescribed in RG22.1; the coupled heat equation as an issue of its own. |
| D10 | `linearKinematics` kept, in both objects. |

## 11. Open points, with recommendations

- **O1 The names.** The objects model a deformable solid continuum and the fields that live in it (displacement,
  temperature, later electric potential). A field in space is another object. *Recommended:* `ObjectSolidFEM` for the
  mesh and `ObjectSolidTetrahedron` for the single element (later `ObjectSolidHexahedron`). "Solid" names the scope of
  D2, "FEM" the computational nature. `FEM` is then added to the permitted abbreviations of CODING_STYLE.md §4 and the
  table of §5; it already names `FEMinterface` and `exudyn.FEM`. A field formulation would later be named by its field
  (for example `ObjectFieldFEM`). The single element does not carry "FEM": it is one element, as the ANCF elements.
- **O2 One element object for TET4 and TET10.** *Recommended: yes*, the type from the number of nodes (4 or 10),
  refused otherwise at `Assemble`. One page, one set of parameters, one class over the templated kernel. A hexahedron
  is a separate object, because its integration and its faces differ.
- **O3 Keeping views consistent with their mesh.** A view copies the mesh's parameters when it is created
  (`CreateSolidElements`). The material is shared by its index, so a change of the material reaches both. The
  integration parameters can diverge if the user modifies one of them. *Recommended:* the copy, plus a check at
  `Assemble` that an inactive element whose nodes all belong to one mesh object has the same
  `numberOfIntegrationPoints`, `linearKinematics` and `materialNumber` - a warning, not an error. A reference from the
  view to its mesh object is not proposed: it would make an element depend on another object.
- **O4 The surface load.** *Recommended:*
  - `MarkerBodySurface`, a marker on a body with a list of faces (triangles of 3 or 6 local node indices of the mesh;
    for an element, its face numbers; for a plate, its upper or lower surface). It provides the access function
    `DisplacementSurfaceNormalIntegral_q`.
  - `LoadSurfacePressure` on it, with a scalar `load`, a `loadUserFunction` of time, and `followerLoad` (True: the
    current normal; False: the reference normal).
  - Its Jacobian: today a load is differentiated numerically by the coordinates of its marker
    (`CSystem::JacobianODE2Loads`), which costs one evaluation of the whole face list per coordinate - too much for
    thousands of faces. The marker therefore gives the load stiffness analytically, and the numerical path remains for
    the other loads.
  - Beams later get a line load on `Marker::BodyLine` in the same way.
- **O5 A body force on the material domain.** Gravity is `LoadMassProportional`. A general volume load (a centrifugal
  field, an electromagnetic body force from a field formulation) would use the reserved `Marker::BodyVolume`.
  *Recommended:* not in RG22.1; named in the issue of O4.
- **O6 Data coordinates of many views.** Each single element with history needs its own data node (Section 4.2). A
  view reads the history of the mesh's data node, not its own, so that its stress is that of the mesh. *Recommended:* a
  view takes the mesh's `dataNodeNumber` and its element index in the mesh (`meshElementIndex`, used only if inactive);
  an active element owns its data node.

## 12. Proposed sub-steps (proposals, not plan steps)

| proposal | content | depends on |
|---|---|---|
| RG22.1.1 | this note and [materials.md](materials.md) | - |
| RG22.1.2 | the material item category, first with density, the solid laws (St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin) and the damping group ([materials.md](materials.md) §8, M.1; or a step of its own, decision M7 there) | - |
| RG22.1.3 | NGsolve import with `meshOrder=2` stores `Tet10` in the C3D10 order; element sets per NGsolve material; FEMinterface test | - |
| RG22.1.4 | the element kernel (TET4, TET10, integration, mass, forces, analytic Jacobian, outputs) and `ObjectSolidTetrahedron` with `activeElement`; tests 1, 4, 5 | 1.2 |
| RG22.1.5 | `ObjectSolidFEM`: the mesh, mass and Jacobian as triplets into the fixed pattern, superelement interface, nodal outputs; `FEMinterface.CreateSolidFEM`, `CreateSolidElements`; tests 2, 3, 6, 7; an example | 1.4, 1.3 for NGsolve meshes only |
| RG22.1.6 | the element loop of the mesh in threads; performance model (block, $10^3$-$10^5$ elements), measured; explicit integration with lumped mass | 1.5 |
| RG22.1.7 | the symbolic user law, the Python law for experiments | 1.4 |
| RG22.1.8 | history data: J2 plasticity, generalized Maxwell; test 8 | 1.4 |
| RG22.1.9 | prescribed temperature with the thermal group of the material; test 9; initial stress | 1.4 |
| RG22.1.10 | mean dilatation for TET10 (near-incompressible) | 1.4 |
| new issues | `MarkerBodySurface` and `LoadSurfacePressure` (O4); temperature as ODE1 unknowns (Section 6.2); deformable triangles in GeneralContact; a system matrix keeping its pattern | - |

RG22.2 can start after RG22.1.5.
