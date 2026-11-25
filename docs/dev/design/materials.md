# Materials as items

A design note of revision2026c step RG22.3: the material as the sixth item category, next to nodes, objects,
markers, loads and sensors. The nonlinear solid elements ([internals/solidTetrahedra.md](../internals/solidTetrahedra.md)) are its
first users. The material is generic: it holds the density and, by physics, the laws and parameters of solids,
beams and plates, damping and inelasticity, and, as a plan, thermal, electrical, magnetic and fluid properties.
Section 9 lists the decisions (maintainer 2026-11-15), Section 8 the sub-steps.

## 1. What exists

| what | where | state |
|---|---|---|
| material containers in the system | `CMaterial` (`src/System/CMaterial.h`), `MainMaterial` (`src/System/MainMaterial.h`), `cMaterials` in `CSystemData` (`src/Main/CSystemData.h:43`), `mainMaterials` in `MainSystemData` (`src/Main/MainSystemData.h:41`) | stubs from 2018: empty base classes and empty lists, no item type, no Python access, no generator. The category was planned from the beginning and never filled. |
| a material class in Python | `MaterialBaseClass`, `KirchhoffMaterial` (`python/exudyn/FEM.py:768-776`) | Young's modulus, Poisson's ratio, density, or per NGsolve material a dict of them; `FEMinterface.ComputePostProcessingModes(material=...)`; `ImportMeshFromNGsolve(mesh, density, youngsModulus, poissonsRatio, ...)` and `CreateNonlinearFEMObjectGenericODE2NGsolve` take the three numbers directly |
| beam sections | `BeamSection` (`definitions/structureDefsOther.py:35`, Python `exu.BeamSection`): the 6 x 6 sectional stiffness and damping matrices, mass per length, the 3 x 3 sectional inertia; taken by ObjectANCFBeam and ObjectBeamGeometricallyExact (`sectionData`). `BeamSectionGeometry` (`structureDefsOther.py:75`): `crossSectionType` (Polygon, Circular), the radii, `polygonalPoints`, for drawing and contact | the resultants of a 3D beam section in one structure, and its geometry apart |
| material parameters in the objects | the parameters of the beams and the plate (`definitions/itemDefsObjects.py`): `massPerLength`, `crossSectionInertia`, `axialStiffness`, `bendingStiffness`, `shearStiffness`, `axialDamping`, `bendingDamping`, `shearDamping`; the thin plate `density`, `thickness`, `strainCoefficients`, `curvatureCoefficients`, `massProportionalDamping` | section resultants per object, not materials: an object holds its own stiffness, and many objects of one beam repeat it |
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

## 3. The proposal: material types by their solid law, the other groups by physics as their parameters

```python
from exudyn.itemInterface import MaterialSolidBasic, LawDampingRayleigh, LawThermalExpansion
steel = mbs.AddMaterial(MaterialSolidBasic(name='steel', density=7850,         #steel: a MaterialIndex
            youngsModulus=2.1e11, poissonsRatio=0.3,
            damping=LawDampingRayleigh(alpha=0, beta=1e-4),
            thermalExpansion=LawThermalExpansion(coefficient=1.2e-5, referenceTemperature=293.15)))
oSolid = mbs.AddObject(ObjectSolidFEM(materialNumber=steel, ...))
mbs.GetMaterial(steel)['youngsModulus']                                  #the dict, a copy
mbs.SetMaterialParameter(steel, 'damping.beta', 2e-4)
```

- **A material type per solid law** (M14). `MaterialSolidBasic` is an item class as `ObjectMassPoint` is one:
  `mbs.AddMaterial` takes it, it has a type name, defaults, validated parameters and a page in the reference manual.
  Further types follow the same way: `MaterialSolidNeoHooke`, `MaterialSolidMooneyRivlin`, `MaterialSolidOrthotropic`,
  `MaterialSolidUser`. There is no general class `Material`: a name that general would bind every model written now
  to today's structure, while a more general interface added later - several laws by region, a material without a
  solid law for a fluid - gets a type name of its own next to these.
- **The parameters of a type**: `name`; `density`, which belongs to no single physics (the mechanical mass and the
  thermal capacity $\rho c$ both use it); the parameters of its solid law, flat (`youngsModulus`, `poissonsRatio`);
  and **the further groups by physics as structure parameters**: `damping`, `plasticity`, `viscoelasticity`,
  `damage`, `thermalExpansion`, `thermalConduction`, `thermalCapacity`. Each holds
  **one law**, a small generated structure with its type and validated, named parameters (`LawDampingRayleigh`,
  `LawPlasticityJ2`, ...); a law is not a material and `AddMaterial` refuses it.
- **The groups are independent**: every solid type combines with any damping, plasticity and thermal law, so there
  is no type per combination of effects - which is what makes LS-DYNA's cards combine badly (Section 2). A
  combination the code cannot handle (a hyperelastic law with additive J2 plasticity) is refused by the object, not
  avoided by the structure.
- **Every group exists**, with a default law whose parameters are zero; a group not given keeps it. So a material
  type has a fixed structure, `GetMaterialDefaults(typeName)` shows all of it, and `GetMaterial` returns the same keys
  for every material of a type.
- **Active groups** (M8). A group is *active* - considered by whoever uses the material - by a clear rule that each
  law declares in its definition: the parameters that define the law, with *all* or *any* of them non-zero. The solid
  law of `MaterialSolidBasic` is active if `youngsModulus` is non-zero (a Poisson's ratio of 0 is valid),
  `LawDampingRayleigh` if `alpha` or `beta` is, `LawPlasticityJ2` if `yieldStress` is, `LawThermalExpansion` if
  `coefficient` is. The rule is applied inside, by one C++ function of the material that the objects call
  (Section 4); it is not part of the Python interface. The rule of each law is listed on its page.
- An object checks at `Assemble` that the groups it needs are active, and refuses it with the object, the material
  and the group named ("ObjectSolidFEM 3: material 0 'steel': the solid law is not active (youngsModulus = 0)").
- Inside, the groups are ordered by physics - `mechanical` (solid, plasticity, viscoelasticity, damage, damping,
  ), `thermal` (expansion, conduction, capacity), later `electrical`, `magnetic`, `fluid` - as the
  behaviors of an Abaqus material; a selection of groups (`StandardMaterial`, Section 5) names a physics or a group.

The material types and the laws of the groups, by the names of their Python classes:

| group (parameter) | material types or laws (first ones in bold) | used by |
|---|---|---|
| solid law (the type) | **`MaterialSolidBasic`** ($E, \nu$: isotropic, St. Venant-Kirchhoff in a nonlinear element, Hooke's law in a linear one), **`MaterialSolidNeoHooke`** ($E, \nu$ or $\mu, \lambda$), **`MaterialSolidMooneyRivlin`** ($c_{10}, c_{01}$, bulk modulus), `MaterialSolidOrthotropic` (9 constants and the axes), `MaterialSolidUser` (symbolic) | solid elements |
| `plasticity` | `LawPlasticityJ2` (yield stress, linear isotropic hardening modulus; later a hardening curve) | solid elements |
| `viscoelasticity` | `LawViscoelasticMaxwell` (per branch: relative modulus and relaxation time) | solid elements |
| `damage` (plan) | a scalar isotropic damage law | solid elements |
| `damping` | **`LawDampingRayleigh`** ($\alpha$ mass-proportional, $\beta$ stiffness-proportional, objective) | solid elements; beams and plates later |
| `thermalExpansion` | **`LawThermalExpansion`** (isotropic coefficient, reference temperature) | thermal strain of the solid |
| `thermalConduction`, `thermalCapacity` | `LawThermalConduction` (isotropic conductivity), `LawThermalCapacity` (specific heat) | the heat equation (later) |
| electrical (plan) | piezoelectric (the coupling matrix $\mathbf{e}$, 3 x 6, the permittivity at constant strain), electrical conductivity | a piezoelectric solid |
| magnetic (plan) | permeability, remanence | a field formulation (not a solid) |
| fluid (plan) | viscosity, bulk modulus, the density of the material; a material type without solid law | hydraulics (`oilBulkModulus`), a fluid formulation |

## 4. In Exudyn

**Python and the item interface.**

- `MaterialIndex` as the sixth index type; `mbs.AddMaterial`, `GetMaterial`, `ModifyMaterial`,
  `GetMaterialParameter`, `SetMaterialParameter` (by a path, `'damping.beta'`), `GetMaterialNumber(name)`,
  `GetMaterialDefaults(typeName)`, `DeleteMaterial` (refused while an object uses it),
  `mbs.systemData.NumberOfMaterials()`. The same pattern as the other categories, which `pybindMainSystem.py` defines
  per category (`AddSensor`, `DeleteSensor`, `GetSensorNumber`, ...).
- **The Python classes are the interface** (M9, M12, M14): the material types (`MaterialSolidBasic`, ...) and the
  laws of the groups (`LawDampingRayleigh`, ...) are generated into `exudyn.itemInterface` like the item classes,
  with their defaults and the validation of their parameters. `AddMaterial` and `ModifyMaterial` take them or the
  dict they convert to, `{'materialType': 'SolidBasic', 'name': ..., 'density': ..., 'youngsModulus': ...,
  'poissonsRatio': ..., 'damping': {'lawType': 'DampingRayleigh', 'alpha': ..., 'beta': ...}, ...}`;
  `GetMaterial(n)` returns that dict, a copy.
- The C++ material is not bound to Python. A flag of `GetMaterial` returning the C++ structure instead of the copy
  (M9) is left for later; it would need setters that increment the change counter.
- The helpers (cross-sections, conversions, the standard materials of Section 5) go into a new module
  `exudyn.materials`.
- A material has no visualization, no output variables and no markers. `print(mbs)` lists the materials.

**C++.**

- **One C++ class** (M12): `CMaterial` holds the density and, per group, the law type (an enum) and the parameters of
  that group's laws; `MainMaterial` converts the dict, as `MainNode` does. The stubs of 2018 are replaced. The Python
  classes can change - a law renamed, split, added with other parameters, a new material type - while the C++ side
  keeps its form: a new law is a new enum value and its parameters, not a new class, and the conversion maps the
  material type to the law of the solid group and each law class to its group.
- **The computation** is free functions on `CMaterial`, switching on the law type, for example for the solid:

  ```cpp
  //! S (Voigt 6) and dS/dE (6 x 6) of the material at an integration point for the elastic deformation gradient Fe,
  //! total Lagrangian; history at the start of the step in, updated history out (#3453)
  void MaterialSolidStress(const CMaterial& material, const Matrix3D& Fe, const MaterialPointState& state,
                           Vector6D& S, Matrix6D& tangent, Real* historyUpdated);
  Real MaterialStrainEnergyDensity(const CMaterial& material, const Matrix3D& Fe, const MaterialPointState& state);
  Index MaterialNumberOfHistoryVariables(const CMaterial& material);   //per integration point, over the active groups
  bool  MaterialIsGroupActive(const CMaterial& material, MaterialGroup group);   //the rule of Section 3
  ```

  The plasticity, viscoelasticity and damage groups wrap the solid law (the return mapping calls it); the element calls
  the composed evaluation once per integration point. A switch per point is negligible against the work at the point,
  and the functions are templated on the scalar type where the element needs automatic differentiation.
- **Looked up, with a change counter.** An object keeps the material index and fetches the `CMaterial` pointer
  when it evaluates, as a marker fetches its node. Each material has a **change counter**, incremented by every
  `ModifyMaterial` and `SetMaterialParameter`. An object that precomputes from the material - the constant mass matrix,
  the linear stiffness of `linearKinematics`, the elasticity tensor $\mathbb{D}_0$, the integration-point constants -
  stores the material index and the counter it computed them with; when either differs, it recomputes them. The check
  is two integer comparisons per object and runs in the serial part before a residual (`PreComputeItems`), never in a
  parallel region; the materials are read only during a region. A material changed in a `preStepUserFunction` thus
  acts in the same step - parameter studies, a stiffness changing in time. A counter is exact and cheap; a hash of the
  parameters would have to be computed at each check.
- **Generators**: `definitions/itemDefsMaterials.py` with the material types and the laws; the item emitters write the
  Python classes, the parameters of `CMaterial` and the conversion in `MainMaterial`; the computation is written by
  hand; the reference manual gets a page *Materials* with its kind section in `itemKindDefinitions.py` (what a
  material is, the groups, the units), one page per material type and per law. The checks of `checkDefinitions` apply
  as to every definition file.
- **The user law** `MaterialSolidUser`: the strain energy $\psi(\Em)$ or the stress $\Sm(\Em)$ as an `exudyn.symbolic`
  expression, the tangent from `esym.Jacobian`, recorded once and evaluated in C++, also in threads (#2978). A Python
  function is possible for experiments; the object then runs serially, as every item with a Python user function does.

**Units**: SI, temperatures in kelvin; the descriptions give the unit of each parameter.

**Naming.** `SC.renderer.materials` are the raytracer's graphics materials (`VSettingsMaterial`). The manual says
*graphics material* for them and *material* for the item; the two share no Python name (`MaterialSolidBasic`, ...
and `VSettingsMaterial`).

## 5. Beams, plates, FEMinterface and standard materials

**Beams and plates: the sections** (revised 2026-11-25, maintainer's points on RG22.3; the open questions in Section 10).

*Done (#3736, #3737, #3739, #3740):* the three classes as described below in *The classes*, `sectionData` of the
beams with scalar parameters and of the plate, the generators with a section, and the section helpers of
exudyn.materials; the text up to there describes the state before.

*What exists.* `BeamSection` holds the resultants of a 3D section: the 6 x 6 stiffness and damping matrices (order
$\varepsilon_x, \gamma_y, \gamma_z, \kappa_x, \kappa_y, \kappa_z$), the mass per length and the 3 x 3 inertia.
`BeamSectionGeometry` holds the shape: `crossSectionType` (Polygon, Circular), the two radii, the polygon points. Both
are defined in `definitions/structureDefsOther.py` as generated structures (`PyBeamSection` derived from the hand-written
`BeamSection` of `src/Main/StructuralElementsDataStructures.h`) - the only structures there that are not settings. Only
ObjectANCFBeam and ObjectBeamGeometricallyExact take them (`sectionData`, converted into their internal parameters by
`MainObject...::SetInternalBeamSection`; `sectionGeometry` of their visualization). The cables and 2D beams and the plate
have scalar parameters instead (Section 1).

*What is missing in the two structures.*

- `BeamSection`: nothing for the beams that use it - the couplings (eccentric centroid or shear centre) are entries of
  the 6 x 6 matrices, the damping is the 6 x 6 `dampingMatrix` $\mathbf{D}$ of the strain rates; no extra
  stiffness-proportional factor (maintainer 2026-11-25, R4): $\mathbf{D}$ holds the damping of each deformation rate.
  A 2D beam takes only $D_{00}$ (axial) and $D_{55}$ (bending about $z$) of it.
- `BeamSectionGeometry`: the description says *visualization and contact*, but no contact reads it - the tube contacts
  (ObjectContactCurveCurve, ObjectContactCircleCurve, ...) have their own radii; the description is corrected to
  *visualization*. A **tube** (inner radius) cannot be drawn, and a polygon has no hole: `crossSectionType` `Tube` with
  `innerRadius` (maintainer 2026-11-25, R3), drawn as two circles of `circleSegments` with their ends. Done (#3735), on
  the structure as it is: the outer radius `crossSectionRadiusY`, `general.circleTiling` segments; `Circular`, which
  was drawn as a line, is drawn as its circle or ellipse.
- `PlateSection` does not exist (below).

*The classes, bound like the other data structures.* `BeamSection`, `BeamSectionGeometry` and the new `PlateSection`
become hand-written C++ classes in `src/Main/StructuralElementsDataStructures.h`, bound through a definition file
`definitions/pybindStructuralElements.py` in the form of `pybindDataStructures.py` (`DefPyStartClass`, the members as
`def_readwrite`/`def_property` with the matrix conversions, `DefPyFinishClass`), and documented on a page *Structural
element data* of the Python-C++ interface (`docs/generated/cInterface/`) instead of the structures pages. The page keeps
every member with its symbol, unit and description; the generated `PyStructuralElementsDataStructures.h` and
`BeamSectionGeometry.h` go. The item pages of ObjectANCFBeam and ObjectBeamGeometricallyExact (`sectionData`,
`sectionGeometry`) link to the class sections. Additionally, each class gets a constructor with keyword arguments
(`BeamSection(stiffnessMatrix=..., massPerLength=...)`), `__repr__`, the dict conversion and pickling.

*The beams with scalar parameters take a section* (the maintainer's preferred variant). ObjectANCFCable,
ObjectANCFCable2D, ObjectALEANCFCable2D and ObjectBeamGeometricallyExact2D get a parameter `sectionData` (a
`BeamSection`, default None) in their item classes; their section parameters (`massPerLength`, `axialStiffness`,
`bendingStiffness`, `shearStiffness`, `crossSectionInertia`, `axialDamping`, `bendingDamping`, `shearDamping`) default
to None there. Exactly one way is given (maintainer 2026-11-25, R2): either `sectionData` and all section parameters
None - the `__init__` of the item class fills them from the section -, or `sectionData` None and the section parameters
given, those not given being 0 as today; a section together with any section parameter raises a ValueError naming the
parameters:

```python
section = em.BeamSectionFromMaterial(steel, em.RectangularSection(0.01, 0.002))   #exudyn.materials
cable = ObjectANCFCable2D(length=0.1, sectionData=section, nodeNumbers=[n0, n1])   #EA, EI, rhoA from the section
beam2D = ObjectBeamGeometricallyExact2D(sectionData=section, bendingDamping=0.01)   #ValueError: section and bendingDamping
beam2D = ObjectBeamGeometricallyExact2D(axialStiffness=EA, bendingStiffness=EI, ...)  #as today, the others 0
```

- The map is declared per parameter in `definitions/itemDefsObjects.py` (`fromSection='stiffnessMatrix[5][5]'` for the
  bending stiffness of a 2D beam about $z$, `[0][0]` for $EA$, `[1][1]` for $GA_y$, `inertia[2][2]` for
  $\rho I_z$, ...), and the item interface emitter writes the filling; the reference page of each object gets the
  table of the map.
- The scalars stay - they are no deprecation - and the C++ objects keep them; `sectionData` is a parameter of the
  item class only, not of the C++ object: the dict given to `AddObject` and returned by `GetObject` has the scalars.
- Entries the object cannot represent are refused, not dropped: a non-zero coupling between the entries it uses (an
  axial-bending coupling `[0][5]` for a 2D beam) raises a ValueError naming the object and the entry; the
  out-of-plane entries of a 3D section are ignored by a 2D beam.
- The export `BeamSection.ToCable2D()` returning the dict of the scalars, the other variant of the maintainer, is then
  not needed; `ObjectANCFCable2D(**section.ToCable2D(), ...)` would duplicate the map.

*Plates.* `PlateSection`: `thickness` (1, 4 or 12 values, as the plate), `density`, `strainCoefficients` and
`curvatureCoefficients` (lists of 3 x 3 matrices, as the plate), `massProportionalDamping`,
`stiffnessProportionalDamping`, `bendingStiffnessProportionalDamping` (the plate has these factors, not a matrix).
ObjectANCFThinPlate takes `sectionData` in its item class in the same way, exactly one way; `shells.ShellMesh` takes a `PlateSection` next to its `youngsModulus`, `poissonsRatio`,
`density` and `thickness` (exactly one of the two ways). `PlateSectionFromMaterial(material, thickness)` in
`exudyn.materials` computes the coefficients of an isotropic plate (the code of `ShellMesh` moved there).

*The beam generators.* `beams.GenerateBeamElementsAlongLine`, `GenerateBeamElementsAlongCurve`, `GenerateStraightBeam`
and the cable functions take `beamSection=None` next to the template: the section fills the section parameters of the
template (all beams, through `sectionData`), the template gives the type, the order and the other parameters; a
template without section parameters and a section is the short form. Without a template, the section with
`beamType='ObjectANCFBeam'` (default) suffices.

*Where material and geometry meet.* `BeamSectionFromMaterial(material, sectionGeometry)` in `exudyn.materials`
computes a `BeamSection` from the solid law (E, $\nu$, density) and a `BeamSectionGeometry` - area, area moments and
torsion constant of the polygon, the circle or the tube; the shear correction from the shape; the damping matrix from
the material's `LawDampingRayleigh` ($\mathbf{D} = \beta\,\mathbf{C}$; $\alpha$ is mass-proportional and belongs to the
object). It is the one place where material and geometry meet.

**FEMinterface.** The methods that take material numbers today also take a material:
`ImportMeshFromNGsolve(mesh, material=None, density=None, youngsModulus=None, poissonsRatio=None, ...)`,
`CreateNonlinearFEMObjectGenericODE2NGsolve(..., material=None, ...)`, `ComputePostProcessingModes(material=...)`.
`material` is a material type (`MaterialSolidBasic`, ...) or its dict everywhere, and also a material index where the
function has the `mbs` (`CreateNonlinearFEMObjectGenericODE2NGsolve(mbs, ...)`, `CreateSolidFEM(mbs, ...)`) (M11).
The old arguments default to None, exactly one way must be given, both is refused; they stay until a deprecation is
decided after a release (M10). Several regions: a material per element set
(`{'steel': material1, 'aluminium': material2}`), with the element sets of the NGsolve import (RG22.1.3).

**`KirchhoffMaterial`** (M15, as decided by D5 of [FEMredesign.md](FEMredesign.md), maintainer 2026-11-25) keeps its
name and moves to `exudyn/FEM/ngsolveInterface.py`: the material data carrier of the NGsolve workflow of
`FEMinterface` - one linear elastic material, or with `materials=` and `fes=` the NGsolve coefficient functions of
several regions - with its attributes and methods (`youngsModulus`, `poissonsRatio`, `density`, `planeStress`,
`elasticityTensor`, `Strain2Stress`, `StrainVector2StressVector`, ...). It is not a material item and is not converted
to one; its docstring says so and points to the material types. Every function that takes it also takes a material
item (RG25.6); once the material items cover the several regions of the NGsolve import, `KirchhoffMaterial` is
deprecated in 1.14.x with expiry 2031. No rename: a rename followed by a deprecation would give users a third name for
one class.

**Standard materials** (M13). A small database of common materials in `exudyn.materials`, with the density,
Young's modulus and Poisson's ratio - typical values at room temperature for examples and first models, not design
values:

```python
import exudyn.materials as em
steel = mbs.AddMaterial(em.StandardMaterial(em.MaterialName.Steel))   #MaterialSolidBasic: density, solid law
alu = em.StandardMaterial(em.MaterialName.Aluminium, groups=['solid'], name='frame')
em.StandardMaterial('Copper', groups=['thermal'])      #refused: no thermal data for Copper in the database
mesh = fem.ImportMeshFromNGsolve(..., material=em.StandardMaterial(em.MaterialName.Titanium))
```

| `MaterialName` | density (kg/m³) | Young's modulus (GPa) | Poisson's ratio |
|---|---|---|---|
| `Steel` (structural) | 7850 | 210 | 0.30 |
| `StainlessSteel` | 8000 | 193 | 0.29 |
| `CastIron` (grey) | 7200 | 110 | 0.26 |
| `Aluminium` (alloy) | 2700 | 70 | 0.33 |
| `Titanium` (Ti-6Al-4V) | 4430 | 114 | 0.34 |
| `Copper` | 8960 | 120 | 0.34 |
| `Glass` (soda-lime) | 2500 | 72 | 0.22 |
| `Concrete` | 2400 | 30 | 0.20 |
| `ABS` | 1050 | 2.3 | 0.35 |
| `PLA` | 1240 | 3.5 | 0.36 |
| `PMMA` | 1190 | 3.2 | 0.37 |
| `Rubber` (soft, natural) | 1100 | 0.001 | 0.49 |

The plastics are nominal values of unfilled grades at room temperature (maintainer 2026-11-25); they creep and depend
on the temperature and, printed, on the direction. `Rubber` is linear only for small strains, with $E$ = 1 MPa
(Shore A about 40); for large strains `MaterialSolidNeoHooke` with the same $E$ and $\nu$, and with $\nu$ = 0.49 the
solid elements need `meanDilatation` against locking.

- `MaterialName` is a Python `Enum` in `exudyn.materials`; a string of the same name is accepted.
- `StandardMaterial(materialName, groups=None, name=None)` returns a `MaterialSolidBasic`: the density, which every
  material has, and the groups selected by `groups` - physics (`'mechanical'`, `'thermal'`) or groups (`'solid'`,
  `'thermalExpansion'`); None selects every group the database has for that material, a group not selected keeps its
  default (zero, inactive). A selected group without data in the database is
  refused, with the material and the group named. `name` defaults to the name of the enum value.
- The data are one dict in `exudyn.materials`, one row per material, a column set per group; the table of the manual is
  generated from it (its docstring). Further groups - `thermalExpansion` and `thermalConduction` first - are added as
  columns when their laws exist.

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
  a law given to `AddMaterial`, a deleted material in use); each law's activation rule, through an object refusing an
  inactive group;
- `StandardMaterial` for each `MaterialName`, with and without `groups`, the refusal of a group without data;
- `BeamSectionFromMaterial` for a rectangle, a circle and a polygon against the closed forms; a beam fed by it equal to
  one with the numbers given directly; `FEMinterface` with a material equal to the old arguments and to
  a `KirchhoffMaterial`;
- each law against its closed form: the stress and the tangent at a given $\Fm$, the tangent against central
  differences of the stress, the strain energy against the integral of the stress along a path;
- the symbolic user law reproducing a built-in law to round-off;
- `SetMaterialParameter` during a simulation: a solid element whose Young's modulus doubles at a time gives the
  stiffness of the second material from that time on; the same with `linearKinematics`, where the precomputed
  stiffness must follow the change counter.

## 8. Sub-steps of RG22.3

RG22.3.1 is done in two parts: RG22.3.1.1 the category in C++ with the dictionary interface (`CMaterial`,
`MainMaterial` converting the dictionary by hand, `MaterialIndex`, the MainSystem functions, pickling; done
2026-11-16), RG22.3.1.2 the generated Python classes and the reference pages (`itemDefsMaterials.py` with `MaterialDefinition`
and `MaterialParameter`, `tools/generators/materialEmitter.py`, which `itemInterfaceEmitter.py` and `itemDocsEmitter.py`
call, the kind *Materials* in `itemKindDefinitions.py`; done 2026-11-16). The conversion in `MainMaterial` stays written
by hand; `materialItemsTest.py` compares the classes with the C++ defaults.

| step | content |
|---|---|
| RG22.3.1 | the category: `MaterialIndex`, the MainSystem functions, `CMaterial`/`MainMaterial` replacing the stubs, the change counter, the activation rule, `definitions/itemDefsMaterials.py` and the generator (the Python classes, the parameters of `CMaterial` and their conversion), the manual page; the material types `MaterialSolidBasic`, `MaterialSolidNeoHooke`, `MaterialSolidMooneyRivlin`, the group `damping` (`LawDampingRayleigh`) |
| RG22.3.2 | `thermalExpansion` for the prescribed temperature of the solid; `thermalConduction` and `thermalCapacity` with the heat equation |
| RG22.1.7 (with the former RG22.3.3) | `MaterialSolidUser` (symbolic), the Python law for experiments |
| RG22.3.4 | `plasticity` (J2) and `viscoelasticity` (Maxwell) with the history variables of the elements; `damage` later |
| RG22.3.5 | the sections (Section 5, revised 2026-11-25): `BeamSection`, `BeamSectionGeometry` and the new `PlateSection` as bound C++ classes (`pybindStructuralElements.py`); `sectionData` in the item classes of the cables, the 2D beams and the plate, filling their scalar parameters; `beamSection=` of the beam generators, `PlateSection` in `ShellMesh`; `exudyn.materials` with `BeamSectionFromMaterial`, `PlateSectionFromMaterial` |
| RG22.3.6 | `FEMinterface` taking a material; `KirchhoffMaterial` kept in `ngsolveInterface.py` (Section 5, D5); done with RG25.6 |
| RG22.3.7 | the standard materials: `MaterialName`, `StandardMaterial` with `groups` (M13) |
| later | `electrical` (piezoelectric), `magnetic`, `fluid` |

RG22.3.1 comes before RG22.1.4 (the element needs a material); RG22.3.2-RG22.3.4 go with RG22.1.7-RG22.1.9;
RG22.3.5-RG22.3.7 are independent of the tetrahedra; RG22.3.7 needs RG22.3.1.

**RG22.3.2 as built** (2026-11-16, #3522, #3533): the group `thermalExpansion` with `LawThermalExpansion`
(`coefficient` $\alpha_T$, `referenceTemperature` $T_0$), active if the coefficient is not zero; in `CMaterial` the law
(`MaterialThermalExpansionLaw::Isotropic`), the coefficient and the reference temperature, converted by hand in
`MainMaterial` as the damping. The solid elements take nodal temperatures (`temperature`) and split
$\Fm = \vartheta\Fm_e$, $\vartheta = 1 + \alpha_T(T - T_0)$ (internals/solidTetrahedra.md section 3). `thermalConduction`
and `thermalCapacity` come with the heat equation of the solid, RG22.3.8.

**The heat equation of the solid (RG22.3.8)**, from the design of the tetrahedra (2026-11-14):

- temperature as unknowns: a NodeGenericODE1 with one coordinate per mesh node (the corner nodes for TET10, or all
  nodes), the heat equation $\rho c\,\dot T = \nabla\cdot(k\nabla T) + Q$ in the reference configuration as ODE1 rows
  of the object, with the capacity and conduction matrices of the same shape functions and integration points; the
  coupling Jacobians ODE2-ODE1 (`ComputeJacobianODE2_ODE1`) and ODE1-ODE2; the thermoelastic heating
  $-T\,\beta_T\,\mathrm{tr}\,\dot\Em$ and the plastic dissipation as sources. It makes the solid the first body with
  ODE2 and ODE1 coordinates.
- the thermal and the mechanical time scales differ by orders of magnitude; the coupled systems of RG5.10 (one
  subsystem thermal with a large step) are the alternative to one monolithic system;
- convection and radiation on surface faces, as the surface pressure is (`pressureFaces`);
- the same route serves a piezoelectric solid (the electric potential as nodal unknowns, the coupling from the
  material); a field in space around moving bodies is a formulation of its own (decision D2 of the tetrahedra).

## 9. Decisions (maintainer 2026-11-15)

| # | decision |
|---|---|
| M1 | One material with groups by physics, not one item type per combination of laws; the material types of M14 carry the groups. |
| M2 | The groups ordered by physics inside; a group is considered only if active (M8, Section 3). |
| M3 | Beams and plates on `BeamSection`/`PlateSection`, computed from a material by the helpers of `exudyn.materials`; the material has no section groups (R1, 2026-11-25; before: section groups in the material) (Section 5). |
| M4 | Beams and the plate fed from a material by Python helpers; `FEMinterface` takes a material, its old arguments default to None; the hydraulic actuator is not considered. |
| M5 | Looked up by index, with a change counter that makes objects recompute their precomputed constants. |
| M6 | The Python classes of the material and its laws in `exudyn.itemInterface`, the helpers in `exudyn.materials`. |
| M7 | A step of its own, RG22.3. |
| M8 | Each law declares a clear activation rule (its defining parameters, all or any non-zero: Young's modulus non-zero, any damping coefficient non-zero), applied inside by one C++ function; not exposed to Python for now (Section 3). |
| M9 | The dict is the interface of the material, as for all items; a flag of `GetMaterial` giving the C++ structure is left for later (Section 4). |
| M10 | The old arguments of `FEMinterface` stay for now, the deprecation decided after a release; `KirchhoffMaterial`: M15. |
| M11 | `FEMinterface` takes a material index only where it knows the `mbs`, a material or its dict everywhere (Section 5). |
| M12 | The Python classes are the interface and may change; inside, one C++ class `CMaterial` with a law type and parameters per group, not bound to Python (Section 4). |
| M13 | A database of standard materials with density, Young's modulus and Poisson's ratio, `MaterialName`, and the selection of groups (Section 5). |

| M14 | Material types named by their solid law (`MaterialSolidBasic`, later `MaterialSolidNeoHooke`, ...), item classes as the object types are, with the other groups as structure parameters (`LawDampingRayleigh`, ...); no general class `Material`, which would bind the models to today's structure, so that a more general interface can be added later (Q8, Section 3). |
| M15 | `KirchhoffMaterial` keeps its name, the data carrier of the NGsolve workflow in `ngsolveInterface.py`, not a material item; deprecated in 1.14.x with expiry 2031 once the material items cover its uses (D5 of FEMredesign.md, 2026-11-25; before: renamed `NGSolveKirchhoffMaterial` with an alias) (Section 5). |

## 10. Decisions on the sections (maintainer 2026-11-25)

| # | question | decision |
|---|---|---|
| R1 | the material groups `beamSection` and `plateSection` (M3) | dropped: beams and plates take a `BeamSection`/`PlateSection`, `BeamSectionFromMaterial` and `PlateSectionFromMaterial` are the link; M3 revised |
| R2 | a section and a scalar section parameter both given | refused (ValueError): either the section with all section parameters None, or no section and the parameters, those not given 0 |
| R3 | a tube in `BeamSectionGeometry` | yes: `crossSectionType` `Tube` with `innerRadius` |
| R4 | `BeamSection.stiffnessProportionalDamping` | no: the `dampingMatrix` holds the damping of each deformation rate; a 2D beam takes $D_{00}$ and $D_{55}$ |
| R5 | `KirchhoffMaterial` | D5 of FEMredesign.md: the name kept, in `ngsolveInterface.py`, deprecated in 1.14.x (M15 revised) |

Further (maintainer 2026-11-25): the standard materials get the plastics ABS, PLA, PMMA and a soft rubber (Section 5).
