# Geometrically nonlinear tetrahedra

A design note of revision2026c step RG22.1 (#3453), for the maintainer's evaluation: linear (TET4) and quadratic
(TET10) tetrahedra on NodePoint coordinates, total Lagrangian, with the mass matrix, the internal forces and an
analytic Jacobian, for meshes imported through `FEMinterface` (NGsolve, Abaqus). It also covers how material laws are
plugged in, the extensions (history variables, damping, thermo-mechanics, incompressibility, prestress) and what the
elements must provide for RG22.2 (#3451). Nothing here is implemented; **Section 11 lists the decisions for the
maintainer**, Section 10 the proposed sub-steps.

## 1. What exists

| what | where | what it gives |
|---|---|---|
| a nonlinear TET4 as a user item | `python/TestModels/userTetrahedronTest.py` (#2988, #3104) | ObjectUserBody on four NodePoint, St. Venant-Kirchhoff, consistent mass, Python user functions; patch test (uniaxial tension, exact $\Fm = \mathrm{diag}(a,b,b)$) and the kinetic energy of a moving cube. **The prototype of the element formulas**; numerical Jacobian, one Python call per element. |
| a nonlinear mesh as one object | `FEMinterface.CreateNonlinearFEMObjectGenericODE2NGsolve` (`python/exudyn/FEM.py:3523`) | ObjectGenericODE2 on all NodePoint, St. Venant-Kirchhoff by an NGsolve `Variation`, force and Jacobian user functions calling `a.Apply` and `a.AssembleLinearization`; needs NGsolve at run time, Python per residual, a re-sorted CSR per Jacobian. A reference for the validation. |
| linear tetrahedra for postprocessing | `FEM.py:913` (`class Tet4`) | linearized strain and stress per element, for the FFRF postprocessing |
| meshes | `FEMinterface` (`FEM.py:1954`): `nodes['Position']`, `elements = [{'Name', 'Tet4' or 'Tet10': array}]`, `surface` with `Trigs` and `Trigs6`, `nodeSets` with weights, `elementSets`, sparse `massMatrix`/`stiffnessMatrix` | Abaqus C3D4/C3D10 (and C3D10H/MH/HS) import as `Tet4`/`Tet10` (`FEM.py:2300-2303`); the Tet10 mid nodes in the Abaqus order 0-1, 1-2, 2-0, 0-3, 1-3, 2-3 (`FEM.py:3247`, #2709). **NGsolve import stores only the 4 vertices as `Tet4`, also with `meshOrder=2`** (`FEM.py:2643-2651, 2685`): the Tet10 connectivity of an NGsolve mesh is missing. |
| test meshes with reference matrices | `python/TestModels/testData/abaqus/blockC3D4.inp`, `blockC3D10.inp` with `_MASS1.mtx`, `_STIF1.mtx`; `testData/netgenTestMesh.npz` | the linear limit can be checked against Abaqus and NGsolve without NGsolve installed |
| superelements | `CObjectSuperElement` (`src/System/CObjectBody.h:262-400`), ObjectGenericODE2 (`definitions/itemDefsObjects.py:1485`) | mesh nodes, `MarkerSuperElementPosition/Rigid` through `InitializeMarkerInterface`/`GetMarkerLocal...` and `GetAccessFunctionSuperElement` (the base class sums over mesh nodes, [internals/superElements.md](../internals/superElements.md) §4), mesh-node output variables (`GetOutputVariableSuperElement`), the `triangleMesh` drawing with 3 or 6 columns and contour colors from mesh-node outputs |
| sparse element matrices | `EXUmath::MatrixContainer` (`src/Linalg/MatrixContainer.h`), `AppendSubmatrixAsTriplets`, `AppendTripletsWithOffset` | an object returns its mass matrix and its Jacobian as triplets in global indices; used by ObjectGenericODE2 and ObjectFFRF (`sparseMassMatrix`, #3449; analytic Jacobian as triplets, #3447; [internals/superElements.md](../internals/superElements.md) §2, §3) |
| automatic differentiation | `EXUmath::AutoDiff<nDiff, Real>` (`src/Utilities/AutomaticDifferentiation.h:44`), `AccessFunctionsAD.h` | used for the ANCF beam curvature terms (`CObjectANCFBeam.cpp:446, 498`) and the full Jacobian of the thin plate: a templated LHS evaluated with `AutoDiff<36>`, two passes for $\qv$ and $\dot\qv$ (`CObjectANCFThinPlate.cpp:2087`) |
| history data | `CObject::GetDataVariablesSize` (`src/System/CObject.h:169`), NodeGenericData; `HasPostNewtonStepBody`/`PostNewtonStepBody` (`CObject.h:143-146`, #3195) | data coordinates are part of the system state: copied to `startOfStepState` at each step (`src/Solver/CSolverBase.cpp:969`), restored with the whole state on a step reduction (`CSolverBase.cpp:1001`), written to the solution file with `exportDataCoordinates` |
| ODE1 coupling | `CObject::ComputeJacobianODE2_ODE1` (`CObject.h:249`), used by ObjectConnectorHydraulicActuatorSimple and ObjectGenericDAE; the implicit solvers integrate ODE1 coordinates | the route for temperatures as unknowns |
| symbolic user functions | recorded expressions evaluated in C++, also in the threads of the parallel loops (#2978, `symbolicUserFunctionThreadsTest.py`), differentiated into a program by `esym.Jacobian` (#3163, symbolicSystem.md §5) | the route for a user material that runs at C++ speed |
| output variable types | `StrainLocal` (28: "Green-Lagrange strain"), `StressLocal` (29: "Second Piola-Kirchhoff stress; component -1 the Mises stress"); `Strain` (26) and `Stress` (27) reserved, "never implemented" (`definitions/outputVariableTypes.py:103-128`) | |
| GeneralContact | `AddSphereWithMarker`, `AddANCFCable`, `AddTrianglesRigidBodyBased` (`definitions/pybindGeneralContact.py:211-225`) | spheres on surface nodes work today; deformable triangles do not exist |

## 2. Architecture: one mesh object or one object per element

The issue names meshes of $10^4$ to $10^5$ elements.

| | A: one object per element (as the ObjectUserBody prototype, but in C++) | B: one mesh object holding all elements |
|---|---|---|
| creation | $10^5$ `AddObject` calls with dicts, $10^5$ CObject/MainObject/VisuObject and LTG arrays | one `AddObject` with an element matrix (nElements x 4 or 10), as `triangleMesh` is passed today |
| parallelism | free: the objects are items of `listComputeObjectODE2LhsNoUF` and of the Jacobian loop (`src/Main/CSystem.cpp:351-372`, `CSystemJacobians.cpp:433`) | the object is **one task**; it must loop over its elements in a region of its own (Section 7.2) |
| residual | per element a virtual call, a local vector and a scatter through the per-thread sparse vectors | one call; the element forces scattered into one vector of the object |
| Jacobian | per element a dense block (TET10: 30 x 30), appended | triplets in global indices from the object, as ObjectFFRF does (#3447) |
| mass matrix | per element, constant | once at `Assemble`, kept as triplets (as ObjectGenericODE2 keeps `massMatrix`), constant (`HasConstantMassMatrix`) |
| `MarkerSuperElementPosition/Rigid` | **impossible**: no object spans the interface nodes | inherited from `CObjectSuperElement` |
| `MarkerNodePosition` on a mesh node | yes | yes |
| `MarkerBodyPosition`, `LoadMassProportional` | per element | on the object (`DisplacementMassIntegral_q`, as ObjectGenericODE2) |
| nodal stress for contour plots | needs the neighbor elements of a node: not available to an element | averaged over the elements of a node inside the object |
| drawing | $10^5$ items drawn one by one | one `triangleMesh` of the surface (`fem.GetSurfaceTriangles`, `GetSurfaceTriangles6`) |
| history data | a NodeGenericData per element | one NodeGenericData for the object |
| RG22.2 | cannot serve (no superelement marker) | serves directly |

**Recommendation: B, one mesh object**, derived from `CObjectSuperElement` like ObjectGenericODE2, on the
NodePoint nodes of the mesh. A decides against itself by the markers alone: a rigid interface (RBE3) over a face, which
every multibody use of a flexible solid needs, exists only on a superelement. A stays possible for small cases and
teaching through ObjectUserBody (the prototype test model keeps that role).

Several materials or element sets: several mesh objects **on shared nodes** - the nodes are system nodes, the
contributions of two objects add up in the system vectors and matrices. This needs no material index per element.

Consequences of B:

- **Assembling**: the object's LTG is three coordinates per node; the element LTG is an index array (nElements x 12
  or 30) built at `Assemble` from the element matrix.
- **Jacobian sparsity**: a TET10 element gives 900 triplets, $10^5$ elements $9\cdot10^7$ triplets, about 1.4 GB of
  triplets before the system matrix sums them. The object should therefore sum its own contributions into a pattern
  fixed at `Assemble` (a CSR of the mesh graph, an index from each element entry to its position) and append one
  triplet per nonzero: about 340 per element for TET10, 3-4 times fewer. A system matrix that keeps its pattern
  between Jacobians (no `setFromTriplets` each time) is a system-level change and an issue of its own.
- **Dense solvers** are useless beyond a few thousand coordinates; the object is meant for `EigenSparse` or Pardiso.

## 3. Kinematics and element formulas

Total Lagrangian, on reference positions $\Xv_i$ (the NodePoint reference coordinates) and displacements $\uv_i$
(the NodePoint coordinates), shape functions $N_i(\xi,\eta,\zeta)$, $\xv = \sum_i N_i (\Xv_i + \uv_i)$:

- deformation gradient $\Fm = \sum_i \xv_i \otimes \nabla_X N_i$, $J = \det \Fm$;
- Green-Lagrange strain $\Em = \frac{1}{2}(\Fm\tp\Fm - \Im)$, right Cauchy-Green tensor $\Cm = \Fm\tp \Fm$;
- second Piola-Kirchhoff stress $\Sm = \partial\psi/\partial\Em$ from the material (Section 4);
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
| stiffness, forces | 1 point, exact | 4 points (degree 2) by default: exact for the linear stiffness, as Abaqus C3D10; the nonlinear integrand (degree 4 for St. Venant-Kirchhoff) is under-integrated, which is the standard; 5, 11 or 14 points as an option |
| consistent mass | closed form $\rho V/20\,(1+\delta_{ij})$ (as the prototype) | degree 4: closed form or a 14-point rule, once |
| lumped mass | $\rho V/4$ per node | HRZ: the diagonal of the consistent matrix scaled to the element mass, $\rho V/36$ per corner, $4\rho V/27$ per mid node (row sums give zero corner masses and are unusable) |

**Locking of TET4**: constant strain per element; it locks in bending (a slender cantilever needs several elements
through the thickness and still converges slowly) and with $\nu \to 0.5$. TET10 is the element for bending and for
quantitative stresses; TET4 is for stiff parts, contact bodies and large meshes from automatic meshers. The note does
not propose any remedy for TET4 bending (no enhanced strains); incompressibility is Section 6.4.

**Lumped mass** gives a diagonal mass matrix: cheap explicit integration (the explicit solvers invert the mass matrix
of each body) with a step limited by the smallest element, $h < L_{min}/c$, $c = \sqrt{E/\rho}$ (up to the Poisson
factor).

## 4. The material interface

### 4.1 Built-in materials, in C++

```cpp
//! a material law at an integration point, total Lagrangian (#3453)
class SolidMaterial
{
public:
    virtual Index NumberOfHistoryVariables() const { return 0; }
    //! S (Voigt 6) and dS/dE (6 x 6) for the deformation gradient F; history at the start of the step in,
    //! updated history out (ignored if NumberOfHistoryVariables() == 0); temperature and step size for the extensions
    virtual void Evaluate(const Matrix3D& F, const MaterialPointState& state, Vector6D& S, Matrix6D& tangent,
                          Real* historyUpdated) const = 0;
    virtual Real StrainEnergyDensity(const Matrix3D& F, const MaterialPointState& state) const;
};
```

One virtual call per integration point costs nothing against the work at the point (Section 8). Materials:

| model | parameters | $\Sm$ |
|---|---|---|
| St. Venant-Kirchhoff | $E, \nu$ | $\lambda\,\mathrm{tr}(\Em)\Im + 2\mu\Em$; valid for small strains with large rotations; unstable in strong compression |
| compressible Neo-Hooke | $E, \nu$ (or $\mu, \lambda$) | $\mu(\Im - \Cm^{-1}) + \lambda \ln J\, \Cm^{-1}$ |
| Mooney-Rivlin | $c_{10}, c_{01}, \kappa$ | from $\psi = c_{10}(\bar I_1-3) + c_{01}(\bar I_2-3) + \frac{\kappa}{2}(J-1)^2$, isochoric invariants |

The item interface carries a material as `materialModel` (a string such as `'StVenantKirchhoff'`, checked at
`Assemble`) and `materialParameters` (a vector whose meaning the model's description lists) - flat, validated
parameters, as the dict-based interface requires. A new built-in material is one class and one line of the factory.

### 4.2 A user material

- **Symbolic** (recommended): the user writes either the strain energy $\psi(\Em)$ or the stress $\Sm(\Em)$ as an
  `exudyn.symbolic` expression; the tangent comes from `esym.Jacobian` (for $\psi$: the stress first, then its
  Jacobian), recorded once. Evaluated in C++, also in the threads of the element loop (#2978). Parameter
  `materialUserFunction`, with `materialModel = 'User'`. The check: for a $\psi$, the stress and tangent of a built-in
  model reproduced to round-off.
- **Python function**: possible with the same signature, but called per integration point and per Newton iteration
  on the main thread - $4\cdot10^5$ calls per residual for $10^5$ TET10. Only for experiments; with it the object runs
  serially, as every item with a Python user function does.
- **New C++ class**: the way for a law that needs speed or internal iterations (a return mapping).

### 4.3 History variables: plasticity, viscoelasticity

A law with history (plastic strain and hardening, the internal stresses of Maxwell branches) needs per integration
point values that belong to the **accepted** state, not to the Newton iterate. Proposed:

- The object takes a `dataNodeNumber`: a NodeGenericData with nElements x nPoints x nHistory data coordinates, checked
  at `Assemble` as ObjectContactCoordinate checks its data node (`src/System/checkPreAssembleConsistenciesObjects.cpp:664`).
- The residual reads the history of the **start of the step** (the data node in `ConfigurationType::StartOfStep`),
  performs the local update (the return mapping) and uses the resulting stress and its consistent tangent; nothing is
  written during Newton - the residual stays a pure function of the coordinates, safe in the threads.
- `PostNewtonStepBody` (#3195) repeats the local update once with the converged coordinates and writes the updated
  history into the current data coordinates, returning error 0 (no discontinuous iteration needed: the
  nonlinearity is inside the residual).
- A step that is rejected restores the whole state, data coordinates included (`CSolverBase.cpp:1001`); the next step
  starts from `startOfStepState` again. The history appears in the solution file (`exportDataCoordinates`), in
  `mbs.systemData.GetSystemState` and in the save/restore of the coupled systems (coupledSystems.md §3).

Rejected: the history as mutable members of the object - not reset by a rejected step, not in the solution file and
not in the system state.

First laws with history: J2 plasticity with linear isotropic hardening, additive in the Green-Lagrange strain
($\Em = \Em_e + \Em_p$; 7 values per point: $\Em_p$ and $\alpha$) - valid for small strains with large rotations, which
is the multibody case; multiplicative finite-strain plasticity ($\Fm = \Fm_e\Fm_p$) later if needed. Viscoelasticity:
generalized Maxwell in $\Sm$ with the recursive update of the internal stresses, 6 values per branch and point.

## 5. The item interface

Proposed name `ObjectSolidMesh` (Section 11, Q2). Parameters:

| parameter | type | meaning |
|---|---|---|
| `nodeNumbers` | ArrayNodeIndex | the NodePoint nodes; mesh node i is `nodeNumbers[i]`, the order of `fem.nodes['Position']` |
| `elementNodes` | MatrixI | one element per row, mesh node indices: 4 columns TET4, 10 columns TET10 (the element type follows from it) |
| `materialModel`, `materialParameters` | string, Vector | Section 4.1 |
| `materialUserFunction` | symbolic or Python | Section 4.2 |
| `density` | Real | |
| `numberOfIntegrationPoints` | Index | 0: the default (1 for TET4, 4 for TET10) |
| `lumpedMass` | Bool | False: consistent |
| `stiffnessProportionalDamping`, `massProportionalDamping` | Real | Section 6.1 |
| `dataNodeNumber` | NodeIndex | invalid if the material has no history |
| `numericalJacobian` | Bool | False; True: the object differentiates each element by central differences - not the system differentiating the whole object, as `numericalJacobian` of ObjectFFRF does (#3447), which would cost nODE2 residuals of the mesh |
| `linearKinematics` | Bool | False; True: $\Em = \mathrm{sym}(\nabla_X\uv)$, $\Sm$ linear - the linear limit for validation and RG22.2 |
| visualization | `triangleMesh` (3 or 6 columns), `showNodes`, `color` | as VObjectGenericODE2 |

Output variables:

- object: `KineticEnergy`, `PotentialEnergy` (strain energy);
- mesh nodes (`GetObjectOutputSuperElement`, `SensorSuperElement`, contour colors): `Position`, `Displacement`,
  `Velocity`, `Acceleration`, and `StrainLocal` / `StressLocal` as Green-Lagrange strain and second Piola-Kirchhoff
  stress, extrapolated from the integration points to the corners (TET10: the linear field of 4 points; mid nodes the
  mean of their edge), averaged over the elements of the node; component -1 the Mises stress. The second
  Piola-Kirchhoff stress lives in the reference configuration, which is the meaning `StressLocal` has for
  ObjectFFRFreducedOrder in its body frame - the two are directly comparable (RG22.2). Cauchy stress as the reserved
  `Stress` type is an option (Q4).
- integration-point values for an element: a later extension (a `GetObjectOutputBody` with `localPosition` as a
  reference point, the element found by `SearchTree` at `Assemble`).

Access functions: those of ObjectGenericODE2 (`ItemAccessFunctionTypes(ownMarkers='SuperElement', ...)` with
`DisplacementMassIntegral_q` from the constant $\int\rho N_i\,dV$).

Python: `FEMinterface.CreateSolidMesh(mbs, materialModel, materialParameters, density, elementSet=None, lumpedMass=False,
color=...)` adds the NodePoint nodes (or takes existing ones, for several element sets on shared nodes), the object and
its surface `triangleMesh` (Trigs6 for TET10), and returns `[objectNumber, nodeList]`, as
`CreateNonlinearFEMObjectGenericODE2NGsolve` does.

## 6. Extensions

### 6.1 Damping

- Mass-proportional: $\alpha\Mm\dot\qv$ - damps rigid-body motion too; for supported parts only (said in the
  description).
- Kelvin-Voigt, objective: a viscous stress $\Sm_v = \beta\,\mathbb{D}_0 : \dot\Em$, $\dot\Em = \mathrm{sym}(\Fm\tp\dot\Fm)$, with
  $\mathbb{D}_0$ the linear elasticity tensor; zero for rigid motion. Its Jacobian has the velocity part
  $\beta\int \Bm\tp\mathbb{D}_0\Bm\,dV$ (factor `factorODE2_t`) and a geometric part from $\Bm(\Fm)$, as in the
  thin plate (`CObjectANCFThinPlate.cpp:2087`).
- Viscoelastic materials (Section 4.3) for frequency-dependent damping.

### 6.2 Thermo-mechanics

Three levels, each usable alone:

1. **Prescribed temperature** (first): a nodal temperature vector (parameter) or a user function of time; the thermal
   stretch $\Fm = \Fm_e \Fm_\theta$, $\Fm_\theta = (1+\alpha_T(T-T_0))\Im$, so the material sees $\Fm_e$; for St.
   Venant-Kirchhoff with small thermal strains equivalently $\Em_e = \Em - \alpha_T (T-T_0)\Im$. ODE2 only, no new
   coordinates.
2. **Temperature as unknowns**: a NodeGenericODE1 with one coordinate per mesh node (corner nodes for TET10 or all
   nodes), the heat equation $\rho c\,\dot T = \nabla\cdot(k\nabla T) + Q$ in the reference configuration as ODE1 rows
   of the object: capacity and conduction matrices from the same shape functions and integration points; the coupling
   Jacobians ODE2-ODE1 (`ComputeJacobianODE2_ODE1`) and ODE1-ODE2. Thermoelastic heating
   ($-T\,\beta_T\,\mathrm{tr}\,\dot\Em$) and plastic dissipation as sources. The thermal and the mechanical time scales
   differ by orders of magnitude; the coupled systems of RG5.10 (one subsystem thermal with a large step) are the
   alternative to one monolithic system.
3. Convection and radiation on surface faces, as the surface loads of Section 6.5.

Level 2 changes the object to one with ODE2 and ODE1 coordinates - the first body of that kind; it is a step of its own.

### 6.3 Initial stress and prestress

- An initial deformed state: the NodePoint initial coordinates (exists).
- A stress-free configuration different from the mesh (shrink fit, assembly prestress): $\Fm = \Fm_e\Fm_0$ with
  $\Fm_0$ per integration point, or an initial stress $\Sm_0$ per integration point added to $\Sm$; both as
  data per point, given by the user or computed by a static solution of another model.

### 6.4 Incompressibility

TET4 and TET10 with displacements only lock for $\nu \to 0.5$; TET10 is usable up to about $\nu = 0.45$. For rubber
($\nu \ge 0.49$): TET10 with an element-constant pressure (mean dilatation: $J$ replaced by its element mean in the
volumetric part of $\psi$, the pressure condensed per element - no new coordinates). Pressure as algebraic coordinates
(mixed $u$-$p$) is not proposed: it makes the system a saddle point and needs AE coordinates for every element.

### 6.5 Loads and contact

- Point loads and supports: `MarkerNodePosition` on the NodePoint (exists); interfaces: `MarkerSuperElementPosition`,
  `MarkerSuperElementRigid` with the node sets and weights of `FEMinterface` (`GetNodeWeightsFromSurfaceAreas`).
- Gravity: `LoadMassProportional` on the object.
- **Surface pressure** (proposed inside the object): faces (3- or 6-node triangles, from `fem.surface` or a node set)
  with a pressure value or a pressure user function of time; follower pressure on the current normal, its load
  stiffness (non-symmetric) in the Jacobian. A load item on a marker cannot carry a face list.
- **Contact**: spheres on the surface nodes with `GeneralContact.AddSphereWithMarker` and `MarkerNodePosition` work
  now (coarse, point-wise). Deformable triangles in GeneralContact (the surface `Trigs` of the object, moving with the
  nodes) are a GeneralContact extension and an issue of its own.

## 7. Jacobian and parallelism

### 7.1 Analytic, AutoDiff or numerical

| | cost per TET10 element | remark |
|---|---|---|
| analytic (Section 3) | $\Bm\tp\mathbb{D}\Bm$ and the geometric term, about $3\cdot10^4$ operations | standard, the element part does not depend on the material: the material gives $\mathbb{D}$ |
| `AutoDiff<30>` on a templated residual (as the thin plate with `AutoDiff<36>`) | about 30 times the residual, $\approx 10^5$ operations; 31 numbers per value | no derivation, but the material must be templated too, and user materials cannot be |
| numerical (`numericalJacobian`) | 60 residuals of the element (central differences) per element, inside the object; the system's numerical Jacobian of the whole object would be nODE2 residuals of the whole mesh - unusable | the check |

**Recommendation: analytic**, with the material tangent from the material (built-in: closed form; symbolic: the
recorded Jacobian; Python: central differences of $\Sm(\Em)$, 6 evaluations per point). `AutoDiff` serves in the test
(a C++ check of one element, or the comparison with `numericalJacobian = True`).

### 7.2 The element loop in threads

The task manager runs one region at a time (`TaskManager::CreateJob`, `src/Utilities/Threading.cpp:504`); a region
inside a region is not supported. A mesh object is one item of the object list, so the system loop over objects stays
serial for a model of a few mesh objects (below `multithreadedLowerLimitResiduals`, [internals/parallelRegions.md](../internals/parallelRegions.md) §3, §7). The object
then opens its own region over its elements:

- only if `TaskManager::JobIsRunning()` is false (`Threading.h:232`, the guard ObjectKinematicTree uses,
  `CObjectKinematicTree.cpp:497`), serially otherwise - e.g. when a model has many mesh objects and the system loop is
  parallel, or inside the combined residual region of #3494;
- forces: one accumulation vector of the object's size per thread (TET10, $10^5$ elements: 0.45 M coordinates, 3.6 MB
  per thread), summed after the loop; element coloring (no two elements of a color share a node) is the alternative
  without the buffers and is kept for later;
- Jacobian: per thread the element blocks summed into the fixed pattern of Section 2, positions owned by color or by
  atomic-free per-thread copies of the values array (pattern size x threads) - to be decided by measurement;
- the object counts as one item for `multithreadedLowerLimit*`; its own limit is a number of elements (about 200).

## 8. Performance expectations

Estimates from operation counts, not measured; sub-step RG22.1.5 measures them.

| | TET4, $10^5$ elements | TET10, $10^5$ elements |
|---|---|---|
| nodes, coordinates | about $2\cdot10^4$, $6\cdot10^4$ | about $1.4\cdot10^5$, $4.2\cdot10^5$ |
| residual, 1 thread | about 0.02 s | about 0.2 s |
| element Jacobians, 1 thread | about 0.1 s | about 1-2 s |
| nonzeros of the system Jacobian | about $2\cdot10^6$ | about $3.5\cdot10^7$ |
| sparse LU (EigenSparse / Pardiso) | seconds | tens of seconds and several GB: modified Newton, Pardiso |

So the realistic range of an implicit simulation with many steps is $10^4$ TET10 or $10^5$ TET4 elements; the
largest meshes are for static solutions or explicit integration with lumped mass, where only residuals are computed.
Against `CreateNonlinearFEMObjectGenericODE2NGsolve`: no NGsolve at run time, no Python per residual, threads, and the
same markers.

## 9. Tests and validation

All as test models in `python/TestModels` (user features, below 2 s each), the large cases in
`python/PerformanceModels`:

1. **Patch test** (from `userTetrahedronTest.py`): the cube of six tetrahedra, uniaxial tension, the exact
   homogeneous solution $\Fm = \mathrm{diag}(a,b,b)$ for St. Venant-Kirchhoff and Neo-Hooke, TET4 and TET10 (mid nodes
   on the edges), to $10^{-10}$; the same cube with the user material reproducing the built-in one.
2. **Linear limit**: the tangent at $\qv = \mathbf{0}$ and the mass matrix against `blockC3D4`/`blockC3D10`
   (`_STIF1.mtx`, `_MASS1.mtx`) and `netgenTestMesh.npz`; with `linearKinematics` the static response against
   ObjectGenericODE2 with the FEMinterface stiffness. (To be checked: the mass integration of Abaqus C3D10.)
3. **Jacobian**: analytic against `numericalJacobian = True` at a deformed, stressed state, for each material, with
   Kelvin-Voigt damping (velocity part), to $10^{-7}$ relative.
4. **Free block**: large rotation and translation of an unsupported block: zero strain energy for rigid motion (exact
   in the total Lagrangian), constant linear and angular momentum, energy drift of second order in the step size
   (trapezoidal rule, spectral radius 1).
5. **Cantilever**: a slender TET10 block ($\nu = 0$) with a tip load against ObjectANCFBeam and
   ObjectBeamGeometricallyExact, large deflection, within the mesh error (about 1 %).
6. **Eigenfrequencies**: the linearized system against `FEMinterface.ComputeEigenmodes` of the same mesh.
7. **History**: uniaxial loading-unloading with J2 plasticity against the analytic stress-strain curve; a forced step
   reduction (adaptive step) giving the same history as a run without it.
8. **Reduced-order comparison** for RG22.2 (Section 9.1).

### 9.1 What RG22.2 needs from the tetrahedra

#3451: the Jacobian of the rotation of `MarkerSuperElementRigid` leaves out the tangent operator `TexpSO3` with
`useAlternativeApproach = False`, while the angular velocity applies it. To be analyzed by comparing the fully
nonlinear model with ObjectFFRFreducedOrder. The tetrahedra must provide:

- the **superelement interface** with the base-class marker sums (`InitializeMarkerInterface`, `GetMarkerLocal...`,
  `GetAccessFunctionSuperElement`), so the same marker code runs on both models;
- the **same mesh and node order** as the FEMinterface the reduced model is built from, so that node sets and weights
  (RBE2/RBE3 interfaces) are shared;
- the **linear limit equal to the FEMinterface matrices** (test 2), so that for small deformations the two models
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

## 10. Proposed sub-steps (proposals, not plan steps)

| proposal | content | depends on |
|---|---|---|
| RG22.1.1 | this note | - |
| RG22.1.2 | NGsolve import with `meshOrder=2` stores `Tet10` in the C3D10 order; element sets per NGsolve material; FEMinterface test | - |
| RG22.1.3 | `ObjectSolidMesh`: TET4, TET10, St. Venant-Kirchhoff, consistent and lumped mass as triplets, internal forces, analytic Jacobian as triplets, `numericalJacobian`, `linearKinematics`, energies, superelement interface; tests 1-4 | 1.2 for NGsolve meshes only |
| RG22.1.4 | `FEMinterface.CreateSolidMesh`, drawing with contour of nodal `StressLocal`/`StrainLocal`, mass-proportional loads; tests 5, 6; an example | 1.3 |
| RG22.1.5 | the element loop in threads, the fixed Jacobian pattern; performance model (block, $10^3$-$10^5$ elements), measured; explicit integration with lumped mass | 1.3 |
| RG22.1.6 | Neo-Hooke, Mooney-Rivlin; Kelvin-Voigt and mass-proportional damping | 1.3 |
| RG22.1.7 | the symbolic user material ($\psi$ or $\Sm$, tangent by `esym.Jacobian`), the Python one for experiments | 1.6 |
| RG22.1.8 | history data: data node, J2 plasticity, generalized Maxwell; test 7 | 1.6 |
| RG22.1.9 | surface pressure (follower) on faces; prescribed temperature (thermal strain); initial stress | 1.4 |
| RG22.1.10 | mean dilatation for TET10 (near-incompressible) | 1.6 |
| new issues | temperature as ODE1 unknowns (Section 6.2, level 2); deformable triangles in GeneralContact; a system matrix keeping its pattern | - |

RG22.2 can start after RG22.1.4.

## 11. Open questions for the maintainer

- **Q1 Architecture.** One mesh object (B) or one object per element (A)? *Recommended: B*; ObjectUserBody remains the
  per-element route for small cases (Section 2).
- **Q2 Name.** `ObjectSolidMesh` (with Hex8/Hex20 possible later), `ObjectTetrahedralMesh` (tetrahedra only), or
  `ObjectSolidFiniteElements`; "FEM" is not an allowed abbreviation (CODING_STYLE.md §4). *Recommended:
  `ObjectSolidMesh`.*
- **Q3 Materials per object.** One material per object, several element sets as several objects on shared nodes, or a
  material index per element? *Recommended: one per object* - no list of material dicts in the item interface.
- **Q4 Stress output.** `StressLocal`/`StrainLocal` as second Piola-Kirchhoff stress and Green-Lagrange strain only,
  or also the reserved `Stress`/`Strain` (26/27) as Cauchy stress and Almansi strain in global coordinates?
  *Recommended: the local ones first* (comparable with ObjectFFRFreducedOrder); Cauchy when a user asks.
- **Q5 Jacobian.** Analytic with the material tangent from the material, or `AutoDiff<30>` over a templated element?
  *Recommended: analytic*, AutoDiff and `numericalJacobian` as checks (Section 7.1).
- **Q6 History storage.** Data coordinates of a NodeGenericData (start-of-step read, `PostNewtonStepBody` write) or
  object-internal arrays? *Recommended: data coordinates* (Section 4.3).
- **Q7 TET10 integration.** 4 points by default (exact linear stiffness, as Abaqus), or exact for St.
  Venant-Kirchhoff (degree 4)? *Recommended: 4 points*, the number as a parameter.
- **Q8 Surface pressure.** Faces inside the object, or a new load item on a face list? *Recommended: inside the
  object* (Section 6.5).
- **Q9 Thermo-mechanics.** Prescribed temperature now and temperatures as ODE1 unknowns as a separate issue, or the
  coupled heat equation within RG22.1? *Recommended: prescribed now, coupled as its own issue.*
- **Q10 `linearKinematics`.** Keep this switch (small, used for validation and RG22.2) or validate the linear limit
  only by the tangent at zero? *Recommended: keep it.*
