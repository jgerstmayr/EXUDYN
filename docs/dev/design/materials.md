# Materials as items

A design note of revision2026c step RG22.3: the material as the sixth item category, next to nodes, objects,
markers, loads and sensors. The nonlinear solid elements ([nonlinearTetrahedra.md](nonlinearTetrahedra.md)) are its
first users. The material is generic: it holds the density and, by physics, the laws and parameters of solids,
beams and plates, damping and inelasticity, and, as a plan, thermal, electrical, magnetic and fluid properties.
Section 9 lists the decisions (maintainer 2026-11-15) and the points still open, Section 8 the sub-steps.

## 1. What exists

| what | where | state |
|---|---|---|
| material containers in the system | `CMaterial` (`src/System/CMaterial.h`), `MainMaterial` (`src/System/MainMaterial.h`), `cMaterials` in `CSystemData` (`src/Main/CSystemData.h:43`), `mainMaterials` in `MainSystemData` (`src/Main/MainSystemData.h:41`) | stubs from 2018: empty base classes and empty lists, no item type, no Python access, no generator. The category was planned from the beginning and never filled. |
| a material class in Python | `MaterialBaseClass`, `KirchhoffMaterial` (`python/exudyn/FEM.py:768-776`) | Young's modulus, Poisson's ratio, density, or per NGsolve material a dict of them; `FEMinterface.ComputePostProcessingModes(material=...)`; `ImportMeshFromNGsolve(mesh, density, youngsModulus, poissonsRatio, ...)` and `CreateNonlinearFEMObjectGenericODE2NGsolve` take the three numbers directly |
| beam sections | `BeamSection` (`definitions/structureDefsOther.py:35`, Python `exu.BeamSection`): the 6 x 6 sectional stiffness and damping matrices, mass per length, the 3 x 3 sectional inertia; taken by ObjectANCFBeam and ObjectBeamGeometricallyExact (`sectionData`). `BeamSectionGeometry` (`structureDefsOther.py:75`): `crossSectionType` (Polygon, Circular), the radii, `polygonalPoints`, for drawing and contact | the resultants of a 3D beam section in one structure, and its geometry apart |
| material parameters in the objects | `physics...` parameters of the beams and the plate (`definitions/itemDefsObjects.py`): `physicsMassPerLength`, `physicsCrossSectionInertia`, `physicsAxialStiffness`, `physicsBendingStiffness`, `physicsShearStiffness`, `physicsAxialDamping`, `physicsBendingDamping`, `physicsShearDamping`; the thin plate `physicsDensity`, `physicsThickness`, `physicsStrainCoefficients`, `physicsCurvatureCoefficients`, `physicsMassProportionalDamping` | section resultants per object, not materials: an object holds its own stiffness, and many objects of one beam repeat it |
| fluid parameters in a connector | `oilBulkModulus` of ObjectConnectorHydraulicActuatorSimple | a property of the oil, in the connector |
| contact pairings | `frictionMaterialIndex` of the GeneralContact items, `frictionPairings` (a matrix of friction coefficients per pair of indices) | a property of a pair of surfaces, not of a material |
| graphics materials | `VSettingsMaterial`, `SC.renderer.materials` (`definitions/structureDefsVisualizationSettings.py:1505`, `pybindRenderer.py:325`) | the raytracer's surface appearance; nothing physical |

## 2. How finite element codes organize materials

- **Abaqus** (and CalculiX, which follows it): one named `*MATERIAL` holds independent **behaviors**: `*DENSITY`,
  `*ELASTIC` (type isotropic, orthotropic, ...), `*HYPERELASTIC` (Neo-Hooke, Mooney-Rivlin, ...), `*PLASTIC`,
  `*VISCOELASTIC`, `*DAMPING` (alpha, beta), `*EXPANSION`, `*CONDUCTIVITY`, `*SPECIFIC HEAT`, `*PIEZOELECTRIC`,
  `*DIELECTRIC`, `*ELECTRICAL CONDUCTIVITY`. A **section** (`*SOLID SECTION`, `*SHELL SECTION`, `*BEAM SECTION`)
  assigns a material to a set of elements and adds the geometry (thickness, cross-section). A `*BEAM GENERAL SECTION`
  gives the section resultants directly.
- **Ansys**: material properties by number (`MP` for linear properties such as EX, PRXY, DENS, ALPX, KXX, C, DAMP;
  `TB` tables for the nonlinear laws); section properties separately (`SECTYPE`, `SECDATA`).
- **Code_Aster**: `DEFI_MATERIAU` with keyword groups `ELAS`, `ECRO_LINE` (hardening), `THER`, `ELAS_HYPER`, ...;
  elements get a material through `AFFE_MATERIAU`, geometry through `AFFE_CARA_ELEM`.
- **LS-DYNA**: one material card per law (`*MAT_ELASTIC`, `*MAT_PIECEWISE_LINEAR_PLASTICITY`, ...), sections
  separately.

What they share: one named material, **groups by physics that are independent of each other**, a law chosen per group,
and the geometry of beams and shells in a section, apart from the material. LS-DYNA's card per law is the exception and
is known for combining badly (a law per combination of effects).

## 3. The proposal: one item `Material` with groups by physics

```python
steel = mbs.AddMaterial(exu.Material(name='steel', density=7850,
            mechanical={'solid':   exu.SolidStVenantKirchhoff(youngsModulus=2.1e11, poissonsRatio=0.3),
                        'damping': exu.DampingRayleigh(alpha=0, beta=1e-4)},
            thermal={'expansion': exu.ThermalExpansionIsotropic(coefficient=1.2e-5, referenceTemperature=293.15)}))
oSolid = mbs.AddObject(ObjectSolidFEM(materialNumber=steel, ...))
mbs.GetMaterial(steel)['mechanical']['solid']['youngsModulus']     #the dict, a copy
mat = mbs.GetMaterial(steel, reference=True)                       #the structure in the system
mat.mechanical.plasticity.IsActive()                                #False: not given, yieldStress = 0
mat.mechanical.damping.beta = 2e-4                                  #acts as SetMaterialParameter
```

- **Top level**: `name`, `density`. The density belongs to no single physics: the mechanical mass and the thermal
  capacity $\rho c$ both use it.
- **Groups by physics**, two levels as `material.mechanical.solid`: a physics (`mechanical`, `thermal`, later
  `electrical`, `magnetic`, `fluid`) contains groups, each group holds **one law** - a small structure with its type
  and validated, named parameters.
- **Every group exists**, with a default law whose parameters are zero; a group not given in the dict keeps it. So a
  material has a fixed structure, `GetMaterialDefaults` shows all of it, and `GetMaterial` returns the same keys for
  every material.
- **Active groups** (M8). A group is *active* - considered by whoever uses the material - by a clear rule that each
  law declares in its definition: the parameters that define the law, with *all* or *any* of them non-zero.
  `SolidStVenantKirchhoff` is active if `youngsModulus` is non-zero (a Poisson's ratio of 0 is valid),
  `DampingRayleigh` if `alpha` or `beta` is, `PlasticityJ2` if `yieldStress` is, `ThermalExpansionIsotropic` if
  `coefficient` is. Each group answers it by its method `IsActive()`, written once from that declaration
  (Section 4); the objects, the helpers of Section 5 and `FEMinterface` call it and do not test parameters themselves.
  The rule of each law is listed on its page.
- An object checks at `Assemble` that the groups it needs are active, and refuses it with the object, the material
  and the group named ("ObjectSolidFEM 3: material 0 'steel': mechanical.solid is not active (youngsModulus = 0)").
- The groups are independent: a solid law combines with any plasticity, damping and thermal law. A combination the
  code cannot handle (a hyperelastic law with additive J2 plasticity) is refused by the object, not avoided by the
  structure.

The groups and laws:

| physics.group | laws (first ones in bold) | used by |
|---|---|---|
| `mechanical.solid` | **`SolidStVenantKirchhoff`** ($E, \nu$), **`SolidNeoHooke`** ($E, \nu$ or $\mu, \lambda$), **`SolidMooneyRivlin`** ($c_{10}, c_{01}$, bulk modulus), `SolidLinearOrthotropic` (9 constants and the axes), `SolidUser` (symbolic) | solid elements |
| `mechanical.plasticity` | `PlasticityJ2` (yield stress, linear isotropic hardening modulus; later a hardening curve) | solid elements |
| `mechanical.viscoelasticity` | `ViscoelasticMaxwell` (per branch: relative modulus and relaxation time) | solid elements |
| `mechanical.damping` | **`DampingRayleigh`** ($\alpha$ mass-proportional, $\beta$ stiffness-proportional, objective) | solid elements; beams and plates later |
| `mechanical.beam` | `BeamSection`, the existing structure (Section 5) | beams |
| `mechanical.plate` | `PlateSection` (thickness, the strain and curvature coefficient matrices, damping), new, built like `BeamSection` | the thin plate (Section 5) |
| `thermal.expansion` | **`ThermalExpansionIsotropic`** (coefficient, reference temperature) | thermal strain of the solid |
| `thermal.conduction`, `thermal.capacity` | `ThermalConductionIsotropic` (conductivity), `ThermalCapacity` (specific heat) | the heat equation (later) |
| `electrical` (plan) | `Piezoelectric` (the coupling matrix $\mathbf{e}$, 3 x 6, the permittivity at constant strain), electrical conductivity | a piezoelectric solid |
| `magnetic` (plan) | permeability, remanence | a field formulation (not a solid) |
| `fluid` (plan) | viscosity, bulk modulus, density from the top level | hydraulics (`oilBulkModulus`), a fluid formulation |

## 4. In Exudyn

**Python and the item interface.**

- `MaterialIndex` as the sixth index type; `mbs.AddMaterial`, `GetMaterial`, `ModifyMaterial`,
  `GetMaterialParameter`, `SetMaterialParameter` (by a path, `'mechanical.solid.youngsModulus'`),
  `GetMaterialNumber(name)`, `GetMaterialDefaults`, `DeleteMaterial` (refused while an object uses it),
  `mbs.systemData.NumberOfMaterials()`. The same pattern as the other categories, which `pybindMainSystem.py` defines
  per category (`AddSensor`, `DeleteSensor`, `GetSensorNumber`, ...).
- **The dict is the interface** (M9), as for every item: `AddMaterial` and `ModifyMaterial` take a dict, nested as
  `{'materialType': 'Material', 'name': ..., 'density': ..., 'mechanical': {'solid': {'lawType': 'NeoHooke', ...}}}`,
  or a material structure (below); `GetMaterial(n)` returns a dict, a copy.
- **The C++ structure** (open point Q7). The material and its laws are C++ classes bound by pybind as `BeamSection`
  and the settings are (`exu.Material`, `exu.SolidNeoHooke`, ...): the groups as attributes
  (`material.mechanical.damping`), the parameters readable and writable, `IsActive()` per group - the same C++
  function the objects call, so the rule and the validation exist once. `exu.Material()` is a material outside a
  system (for `FEMinterface`, Section 5); it converts to and from the dict.
- **A reference into the system** (open point Q5): `mbs.GetMaterial(n, reference=True)` returns the material the system
  holds, not a copy. A write through it increments the material's change counter (the bound setters do that), so it
  acts as `ModifyMaterial`, from the next residual.
- The helpers (cross-sections, conversions) go into a new module `exudyn.materials`.
- A material has no visualization, no output variables and no markers. `print(mbs)` lists the materials.

**C++.**

- `CMaterial` holds the density and a pointer per group to a law; `MainMaterial` converts the dict, as `MainNode`
  does. The stubs of 2018 are replaced.
- A law is a class with virtual functions per kind of group, for example for `mechanical.solid`:

  ```cpp
  //! the stress of a solid law at an integration point, total Lagrangian (#3453)
  class CSolidLaw
  {
  public:
      virtual Index NumberOfHistoryVariables() const { return 0; }
      //! S (Voigt 6) and dS/dE (6 x 6) for the elastic deformation gradient Fe; history at the start of the step in,
      //! updated history out (ignored if NumberOfHistoryVariables() == 0)
      virtual void Evaluate(const Matrix3D& Fe, const MaterialPointState& state, Vector6D& S, Matrix6D& tangent,
                            Real* historyUpdated) const = 0;
      virtual Real StrainEnergyDensity(const Matrix3D& Fe, const MaterialPointState& state) const = 0;
  };
  ```

  The plasticity and viscoelasticity groups wrap the solid law (the return mapping calls it); the element calls the
  composed evaluation once per integration point. One virtual call per point is negligible against the work at the
  point.
- **Looked up, with a change counter.** An object keeps the material index and fetches the `CMaterial` pointer
  when it evaluates, as a marker fetches its node. Each material has a **change counter**, incremented by every
  `ModifyMaterial` and `SetMaterialParameter`. An object that precomputes from the material - the constant mass matrix,
  the linear stiffness of `linearKinematics`, the elasticity tensor $\mathbb{D}_0$, the integration-point constants -
  stores the material index and the counter it computed them with; when either differs, it recomputes them. The check
  is two integer comparisons per object and runs in the serial part before a residual (`PreComputeItems`), never in a
  parallel region; the materials are read only during a region. A material changed in a `preStepUserFunction` thus
  acts in the same step - parameter studies, a stiffness changing in time. A counter is exact and cheap; a hash of the
  parameters would have to be computed at each check.
- **Generators**: `definitions/itemDefsMaterials.py` with the material and its laws; the item emitters write
  `CMaterial...`, `MainMaterial...` and the Python classes; the reference manual gets a page *Materials* with its kind
  section in `itemKindDefinitions.py` (what a material is, the groups, the units), one page per law. The checks of
  `checkDefinitions` apply as to every definition file.
- **The user law** `SolidUser`: the strain energy $\psi(\Em)$ or the stress $\Sm(\Em)$ as an `exudyn.symbolic`
  expression, the tangent from `esym.Jacobian`, recorded once and evaluated in C++, also in threads (#2978). A Python
  function is possible for experiments; the object then runs serially, as every item with a Python user function does.

**Units**: SI, temperatures in kelvin; the descriptions give the unit of each parameter.

**Naming.** `SC.renderer.materials` are the raytracer's graphics materials (`VSettingsMaterial`). The manual says
*graphics material* for them and *material* for the item; the two share no Python name (`Material` and
`VSettingsMaterial`).

## 5. Beams, plates and FEMinterface

**Beams.** Exudyn has the section structure already: `BeamSection` holds the resultants of a 3D section (the 6 x 6
stiffness and damping matrices, mass per length, the 3 x 3 inertia), `BeamSectionGeometry` the shape (polygon or
circle/ellipse) for drawing and contact. The material uses them, it does not repeat them:

- `mechanical.beam` **is** a `BeamSection`: the same generated structure, one definition. A material of a beam is then
  a material in one cross-section - two steel beams of different sections are two materials, as an Abaqus general beam
  section.
- `BeamSectionFromMaterial(material, sectionGeometry)` in `exudyn.materials` computes a `BeamSection` from the solid
  law (E, $\nu$, density) and a `BeamSectionGeometry` - area, area moments and torsion constant of the polygon or the
  ellipse; the shear correction from the shape. It is the one place where material and geometry meet.
- The beams with scalar parameters (ObjectANCFCable, ObjectANCFCable2D, ObjectBeamGeometricallyExact2D:
  `physicsBendingStiffness`, `physicsAxialStiffness`, ...) get a helper that fills them from a `BeamSection` (EA, EI,
  GA from its stiffness matrix), so that all beams can be fed from one material.
- To be homogenized later: the scalar parameters of the 2D beams and cables replaced by a `BeamSection` (an issue of
  its own, with the deprecation of the scalars).

**Plates.** `mechanical.plate` is a `PlateSection`, defined like `BeamSection`: thickness, the strain and curvature
coefficient matrices (the `physicsStrainCoefficients` and `physicsCurvatureCoefficients` of ObjectANCFThinPlate),
damping. `PlateSectionFromMaterial(material, thickness)` computes it for an isotropic plate; a helper fills the plate's
`physics...` parameters from it.

**FEMinterface.** The methods that take material numbers today also take a material:
`ImportMeshFromNGsolve(mesh, material=None, density=None, youngsModulus=None, poissonsRatio=None, ...)`,
`CreateNonlinearFEMObjectGenericODE2NGsolve(..., material=None, ...)`, `ComputePostProcessingModes(material=...)`.
`material` is a material dict or structure everywhere, and also a material index where the function has the `mbs`
(`CreateNonlinearFEMObjectGenericODE2NGsolve(mbs, ...)`, `CreateSolidFEM(mbs, ...)`) (M11). The old arguments default
to None, exactly one way must be given, both is refused; they stay until a deprecation is decided after a release
(M10).

**`KirchhoffMaterial`** becomes a material dict (M10): a subclass of `dict` holding the material - `density`, and
`mechanical.solid` as `SolidStVenantKirchhoff` with its Young's modulus and Poisson's ratio - and keeping its
attributes and methods (`youngsModulus`, `poissonsRatio`, `density`, `planeStress`, `elasticityTensor`,
`Strain2Stress`, `StrainVector2StressVector`, ...). A function that takes a material dict accepts it, and code using
its methods works unchanged: 20 files of `python/` use it. A constructor cannot return a dict, therefore the subclass.
`planeStress` stays an attribute: a plane state belongs to the element or the section, not to the material. The form
for several regions (`materials=` with `fes=`, NGsolve coefficient functions per region) holds no single material
(open point Q6).

**Not considered:** the hydraulic actuator (`oilBulkModulus` and the other data of the hydraulics are too special for a
material) and the rigid body (inertia is not a material; the inertia helpers may take a material for the density).

## 6. What the material is not

- **Contact and friction** stay a property of a pair of surfaces (`frictionPairings` of GeneralContact). A later
  pairing may be defined by two materials; nothing in the item changes for that.
- **The inertia of a rigid body** is not a material: `RigidBodyInertia` stays as it is (Section 5).
- **The hydraulics** keep their parameters (Section 5).
- **Graphics** (Section 4, Naming).

## 7. Tests

As test models (user features):

- creating, modifying, reading and deleting materials; the refusals (inactive group, unknown law, invalid parameter,
  a deleted material in use); `IsActive()` for each law's rule; a write through `GetMaterial(reference=True)` acting
  as `SetMaterialParameter`;
- `BeamSectionFromMaterial` for a rectangle, a circle and a polygon against the closed forms; a beam fed by it equal to
  one with the numbers given directly; `FEMinterface` with a material equal to the old arguments and to
  `KirchhoffMaterial`;
- each law against its closed form: the stress and the tangent at a given $\Fm$, the tangent against central
  differences of the stress, the strain energy against the integral of the stress along a path;
- the symbolic user law reproducing a built-in law to round-off;
- `SetMaterialParameter` during a simulation: a solid element whose Young's modulus doubles at a time gives the
  stiffness of the second material from that time on; the same with `linearKinematics`, where the precomputed
  stiffness must follow the change counter.

## 8. Sub-steps of RG22.3

| step | content |
|---|---|
| RG22.3.1 | the category: `MaterialIndex`, the MainSystem functions, `CMaterial`/`MainMaterial` replacing the stubs, the change counter, `IsActive()` per group, `GetMaterial(reference=True)`, `definitions/itemDefsMaterials.py` and the generator, the manual page; `Material` with `density`, `mechanical.solid` (St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin), `mechanical.damping` (Rayleigh) |
| RG22.3.2 | `thermal.expansion` for the prescribed temperature of the solid; `thermal.conduction` and `thermal.capacity` with the heat equation |
| RG22.3.3 | `SolidUser` (symbolic), the Python law for experiments |
| RG22.3.4 | `mechanical.plasticity` (J2) and `mechanical.viscoelasticity` (Maxwell) with the history variables of the elements |
| RG22.3.5 | `mechanical.beam` as `BeamSection`, `PlateSection` and `mechanical.plate`; `exudyn.materials` with `BeamSectionFromMaterial`, `PlateSectionFromMaterial` and the helpers filling the beams' and the plate's parameters |
| RG22.3.6 | `FEMinterface` taking a material, `KirchhoffMaterial` as a material dict (Section 5) |
| later | `electrical` (piezoelectric), `magnetic`, `fluid`; the 2D beams on `BeamSection` |

RG22.3.1 comes before RG22.1.4 (the element needs a material); RG22.3.2-RG22.3.4 go with RG22.1.7-RG22.1.9;
RG22.3.5 and RG22.3.6 are independent of the tetrahedra.

## 9. Decisions (maintainer 2026-11-15) and open points

| # | decision |
|---|---|
| M1 | One item `Material` with groups by physics, not one item type per law. |
| M2 | Two levels (`mechanical.solid`); a group is considered only if active, which a method of the material says (Section 3). |
| M3 | Beams and plates as section groups in the material, built on the existing `BeamSection`/`BeamSectionGeometry`; the beam structures homogenized later (Section 5). |
| M4 | Beams and the plate fed from a material by Python helpers; `FEMinterface` takes a material, its old arguments default to None; the hydraulic actuator is not considered. |
| M5 | Looked up by index, with a change counter that makes objects recompute their precomputed constants. |
| M6 | The helpers in `exudyn.materials`; where the law structures live is open point Q7. |
| M7 | A step of its own, RG22.3. |
| M8 | Each law declares a clear activation rule (its defining parameters, all or any non-zero: Young's modulus non-zero, any damping coefficient non-zero), and each group has a method `IsActive()` that applies it (Section 3). |
| M9 | The dict is the interface of the material, as for all items; a flag of `GetMaterial` gives the C++ structure instead of the dict copy (Section 4). |
| M10 | The old arguments of `FEMinterface` stay for now, the deprecation decided after a release; `KirchhoffMaterial` becomes a material dict that keeps its methods (Section 5). |
| M11 | `FEMinterface` takes a material index only where it knows the `mbs`, a material dict or structure everywhere (Section 5). |

Open, with recommendations:

- **Q5 The reference of `GetMaterial`.** `mbs.GetMaterial(n, reference=True)`: the live material of the system, or a
  copy as structure? *Recommended:* live, as `SC.visualizationSettings` is, with setters that increment the change
  counter, so that `ref.mechanical.solid.youngsModulus = 2e11` acts as `SetMaterialParameter` from the next residual;
  the structure generator gets this kind of setter as an option. A copy would be a third way to read a material and
  could not change it. The flag name `reference` (alternatives: `asStructure`, `live`).
- **Q6 `KirchhoffMaterial` for several regions.** With `materials=` and `fes=` it holds NGsolve coefficient functions
  per region, no single material. *Recommended:* it stays as it is in that form - still a dict subclass, but empty, so
  that a function needing a material refuses it with a message; the new way for several regions is a material per
  element set (`{'steel': material1, 'aluminium': material2}`), with the element sets of the NGsolve import
  (RG22.1.3).
- **Q7 One material class, in C++.** Decision M6 put the law structures into `exudyn.itemInterface` as generated
  Python classes. With the C++ structure of M9 there would be two classes of each law, each with its own validation
  and `IsActive()`. *Recommended:* only the C++ structures, bound by pybind as `BeamSection` and the settings
  (`exu.Material`, `exu.SolidNeoHooke`), defined in `definitions/` and generated; no Python copy in `itemInterface`.
  The structure generator then needs a member whose type is one of several laws (the law of a group), which it does
  not have today.
