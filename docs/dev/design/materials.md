# Materials as items

A design note of revision2026c step RG22.1 (#3453): the material as the sixth item category, next to nodes, objects,
markers, loads and sensors. The nonlinear solid elements ([nonlinearTetrahedra.md](nonlinearTetrahedra.md)) are its
first users. The material is generic: it holds the density and, by physics, the laws and parameters of solids,
beams and plates, damping and inelasticity, and, as a plan, thermal, electrical, magnetic and fluid properties.
Section 9 lists the decisions for the maintainer, Section 8 the proposed sub-steps.

## 1. What exists

| what | where | state |
|---|---|---|
| material containers in the system | `CMaterial` (`src/System/CMaterial.h`), `MainMaterial` (`src/System/MainMaterial.h`), `cMaterials` in `CSystemData` (`src/Main/CSystemData.h:43`), `mainMaterials` in `MainSystemData` (`src/Main/MainSystemData.h:41`) | stubs from 2018: empty base classes and empty lists, no item type, no Python access, no generator. The category was planned from the beginning and never filled. |
| a material class in Python | `MaterialBaseClass`, `KirchhoffMaterial` (`python/exudyn/FEM.py:768-776`) | Young's modulus, Poisson's ratio, density, or per NGsolve material a dict of them; used by `FEMinterface` to compute the linear mass and stiffness matrices with NGsolve |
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
                        'plasticity': exu.PlasticityJ2(yieldStress=3.5e8, hardeningModulus=1e9),
                        'damping': exu.DampingRayleigh(alpha=0, beta=1e-4)},
            thermal={'expansion':  exu.ThermalExpansionIsotropic(coefficient=1.2e-5, referenceTemperature=293.15),
                     'conduction': exu.ThermalConductionIsotropic(conductivity=50),
                     'capacity':   exu.ThermalCapacity(specificHeat=460)}))
oSolid = mbs.AddObject(ObjectSolidFEM(materialNumber=steel, ...))
```

- **Top level**: `name`, `density`. The density belongs to no single physics: the mechanical mass and the thermal
  capacity $\rho c$ both use it.
- **Groups by physics**, two levels as `material.mechanical.solid`: a physics (`mechanical`, `thermal`, later
  `electrical`, `magnetic`, `fluid`) contains groups, each group holds **one law** - a small structure with a type and
  validated, named parameters. An absent group is None.
- An object checks at `Assemble` that its material has the groups it needs, and refuses it with the object, the
  material and the missing group named ("ObjectSolidFEM 3: material 0 'steel' has no mechanical.solid law").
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
| `mechanical.beam` | `BeamSectionResultants` (axial, bending (2), shear (2) and torsional stiffness, mass per length, cross-section inertia, the dampings) | beams (Section 5) |
| `mechanical.plate` | `PlateSectionResultants` (thickness, the strain and curvature coefficient matrices, density per area) | the thin plate (Section 5) |
| `thermal.expansion` | **`ThermalExpansionIsotropic`** (coefficient, reference temperature) | thermal strain of the solid |
| `thermal.conduction`, `thermal.capacity` | `ThermalConductionIsotropic` (conductivity), `ThermalCapacity` (specific heat) | the heat equation (later) |
| `electrical` (plan) | `Piezoelectric` (the coupling matrix $\mathbf{e}$, 3 x 6, the permittivity at constant strain), electrical conductivity | a piezoelectric solid |
| `magnetic` (plan) | permeability, remanence | a field formulation (not a solid) |
| `fluid` (plan) | viscosity, bulk modulus, density from the top level | hydraulics (`oilBulkModulus`), a fluid formulation |

## 4. In Exudyn

**Python and the item interface.**

- `MaterialIndex` as the sixth index type; `mbs.AddMaterial`, `GetMaterial`, `ModifyMaterial`,
  `GetMaterialParameter`, `SetMaterialParameter` (by name, also a path `'mechanical.solid.youngsModulus'`),
  `GetMaterialNumber(name)`, `GetMaterialDefaults`, `DeleteMaterial` (refused while an object uses it),
  `mbs.systemData.NumberOfMaterials()`. The same pattern as the other categories, which `pybindMainSystem.py` defines
  per category (`AddSensor`, `DeleteSensor`, `GetSensorNumber`, ...).
- The Python classes `Material` and the law structures (`SolidNeoHooke`, ...) are generated like the item classes of
  `itemInterface.py`, with their defaults and the validation of their parameters. A dict works as well, nested as
  `{'materialType': 'Material', 'name': ..., 'density': ..., 'mechanical': {'solid': {'lawType': 'NeoHooke', ...}}}`.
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
- **Referenced, not copied**: an object keeps the material index and fetches the `CMaterial` pointer at each
  evaluation, as a marker fetches its node. `SetMaterialParameter` in a `preStepUserFunction` therefore takes effect at
  the next evaluation, which serves parameter studies and a stiffness changing in time. Derived constants (the Lamé
  parameters, the elasticity tensor $\mathbb{D}_0$) are recomputed when a parameter is set, not per evaluation.
  During a parallel region the materials are read only.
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

## 5. Beams and plates

The beams and the thin plate take **section resultants**: axial and bending stiffness, mass per length, the strain and
curvature coefficient matrices. They depend on the material and on the geometry of the cross-section or the
thickness. Two ways to put them into the material:

- **Resultants as a material group** (`mechanical.beam`, `mechanical.plate`), as Abaqus' general beam section: the
  material holds what the beam needs, given directly or computed by a helper from a solid law and a cross-section
  (`BeamSectionResultantsFromSolid(material, crossSection)` with a rectangle, a circle, a tube, or given area and
  inertias). A material then stands for a material in one cross-section: two beams of steel with different sections
  are two materials.
- **A section as its own item** (as all the codes above): the material only per volume, the section adds the geometry.
  That is a seventh item category for what the resultants give already.

*Recommended*: the resultant groups, as the beams and the plate are written in resultants. The existing objects keep
their `physics...` parameters; the material does not replace them in RG22.1 (decision M4).

## 6. What the material is not

- **Contact and friction** stay a property of a pair of surfaces (`frictionPairings` of GeneralContact). A later
  pairing may be defined by two materials; nothing in the item changes for that.
- **The inertia of a rigid body** is not a material: `RigidBodyInertia` stays as it is. Its helpers (`InertiaCuboid`,
  ...) may take a material for the density (`density=material` as an alternative to a number), in Python.
- **Graphics** (Section 4, Naming).

## 7. Tests

As test models (user features):

- creating, modifying, reading and deleting materials; the refusals (missing group, unknown law, invalid parameter, a
  deleted material in use);
- each law against its closed form: the stress and the tangent at a given $\Fm$, the tangent against central
  differences of the stress, the strain energy against the integral of the stress along a path;
- the symbolic user law reproducing a built-in law to round-off;
- `SetMaterialParameter` during a simulation: a solid element whose Young's modulus doubles at a time gives the
  stiffness of the second material from that time on.

## 8. Proposed sub-steps (proposals, not plan steps)

| proposal | content |
|---|---|
| M.1 | the category: `MaterialIndex`, the MainSystem functions, `CMaterial`/`MainMaterial` replacing the stubs, `definitions/itemDefsMaterials.py` and the generator, the manual page; `Material` with `density` and the group `mechanical.solid` (St. Venant-Kirchhoff, Neo-Hooke, Mooney-Rivlin), `mechanical.damping` (Rayleigh) |
| M.2 | `thermal.expansion` for the prescribed temperature of the solid; `thermal.conduction` and `thermal.capacity` with the heat equation |
| M.3 | `SolidUser` (symbolic), the Python law for experiments |
| M.4 | `mechanical.plasticity` (J2) and `mechanical.viscoelasticity` (Maxwell) with the history variables of the elements |
| M.5 | `mechanical.beam`, `mechanical.plate` and the helpers from solid laws and cross-sections; Python helpers that fill the `physics...` parameters of the existing beams and the plate from a material |
| later | `electrical` (piezoelectric), `magnetic`, `fluid`; an optional `materialNumber` for the existing beams and connectors (M4) |

M.1 is RG22.1.2 of [nonlinearTetrahedra.md](nonlinearTetrahedra.md) §12, M.2-M.4 go with RG22.1.7-RG22.1.9. M.5 is
independent of the tetrahedra.

## 9. Decisions for the maintainer

| # | question | recommendation |
|---|---|---|
| M1 | one item `Material` with groups by physics (Section 3), or one item type per law (`MaterialNeoHooke`, flat, as the other items) | groups: the laws combine (solid, plasticity, damping, thermal) without a type per combination; every finite element code but LS-DYNA does it so |
| M2 | two levels (`mechanical.solid`, `thermal.expansion`, ...) or one level (`solid`, `plasticity`, `damping`, `expansion`, ...) | two levels, as you wrote it: the physics is the first word of every parameter path, and new physics come without new top-level names |
| M3 | beams and plates: resultant groups in the material, or a section item (Section 5) | resultant groups; a section item only if a beam is ever written in material and geometry |
| M4 | the existing beams, the plate and the hydraulic connector: unchanged, Python helpers filling their parameters from a material, or a `materialNumber` in C++ | unchanged in RG22.1, Python helpers in M.5; a `materialNumber` only when such an object is redesigned - two sources for the same stiffness in one object is what the rule of one place forbids |
| M5 | materials referenced at each evaluation (a change acts at once) or copied at `Assemble` | referenced, as markers reference nodes |
| M6 | the law structures as generated classes in `exu` (`exu.SolidNeoHooke`) or in a module `exudyn.materials` | the generated classes in `exudyn.itemInterface` with the item classes, so that `from exudyn.itemInterface import *` gives them; helpers (cross-sections) in `exudyn.materials` |
| M7 | an issue and plan steps: the category as RG22.1.2 (inside the tetrahedra), or a new step of its own in RG22 | a new step RG22.3 *Materials as items*, since beams, plates and hydraulics use it beyond the tetrahedra; RG22.1.2 depends on its first sub-step - proposed here, to be approved |
