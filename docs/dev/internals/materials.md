# Materials and sections inside

How the material items - the sixth item category, next to nodes, objects, markers, loads and sensors - are built: the
C++ classes, the dictionary interface, the generated Python classes and pages, the activation rule, the change
counter; and the beam and plate sections with the helpers of `exudyn.materials` that compute them from a material. For
whoever adds a law, a material type or a section; what the solid elements do with a material is
[solidTetrahedra.md](solidTetrahedra.md) section 3, the parameters are on the item pages of the materials.

## 1. Files

| file | contents |
|---|---|
| `src/System/CMaterial.h` | `CMaterial`: the density and, per group, the law (an enum) and its parameters; the enums `MaterialSolidLaw`, `MaterialDampingLaw`, `MaterialThermalExpansionLaw`, `MaterialPlasticityLaw`, `MaterialViscoelasticityLaw`, `MaterialGroup`; `MaterialIsGroupActive`, `MaterialNumberOfHistoryVariables` and the history sizes |
| `src/System/CMaterialSolid.h` | namespace `MaterialSolid`: the solid laws as free functions on `CMaterial` - `LameConstants`, `LinearElasticity`, `Stress` ($\Sm$ and $\mathbb{D}$), `StrainEnergyDensity`, the invariant laws - and the declarations of the user law (`UserStress`, `UserPostNewton`, in `evaluateUserFunctions.cpp`) |
| `src/System/CMaterialUser.h` | `MaterialUserLaw`: the `stressUserFunction` and `postNewtonUserFunction` of `MaterialSolidUser`, apart because they need pybind11 |
| `src/System/MainMaterial.h` | `MainMaterial`: name, material type, the conversion from and to the dictionary, by hand |
| `src/Main/CSystemData.h`, `MainSystemData.h` | `cMaterials`, `mainMaterials`: the containers, owned by the system |
| `src/Main/MainSystem.cpp` | `PyAddMaterial`, `PyDeleteMaterial`, `PyGetMaterialNumber`, `PyGetMaterial`, `PyModifyMaterial`, `PyGetMaterialDefaults`, `PyGetMaterialHistorySize`, `PyGetMaterialParameter`, `PySetMaterialParameter`; the materials in `GetDictionary`/`SetDictionary` (pickling, copies), added before the objects |
| `definitions/itemDefsMaterials.py` | the material types and the laws: `MaterialDefinition`, `MaterialParameter` (`definitions/definitionTypes.py`) |
| `tools/generators/materialEmitter.py` | the Python classes of `exudyn.itemInterface`, the reference pages and the symbolic user functions of the materials; called by `itemInterfaceEmitter.py`, `itemDocsEmitter.py` and `itemHeaderEmitter.py` |
| `src/Main/StructuralElementsDataStructures.h`, `src/Pymodules/PyStructuralElements.h`, `definitions/pybindStructuralElements.py` | `BeamSection`, `BeamSectionGeometry`, `PlateSection` (section 6) |
| `python/exudyn/materials.py` | `MaterialName`, `standardMaterialData`, `StandardMaterial`; `RectangularSection`, `CircularSection`, `TubeSection`, `BeamSectionFromMaterial`, `PlaneStressMatrix`, `PlateSectionFromMaterial` |

Tests: `materialItemsTest.py` (the Python classes against the C++ defaults and parameters, the refusals),
`standardMaterialsTest.py`, `materialSolidUser*Test.py`, `beamSection*Test.py`, `FEMmaterialArgumentsTest.py`.

## 2. Material types and laws

A **material type** is named by its solid law - `MaterialSolidBasic` (St. Venant-Kirchhoff in a nonlinear element,
Hooke's law in a linear one), `MaterialSolidNeoHooke`, `MaterialSolidMooneyRivlin`, `MaterialSolidUser` - and has the
name, the density, the parameters of its solid law flat (`youngsModulus`, `poissonsRatio`; `c10`, `c01`,
`bulkModulus`; the user functions), and the **groups by physics as structure parameters**: `damping`,
`thermalExpansion`, `plasticity`, `viscoelasticity`. Each group holds one **law**, a small class with its type and
parameters (`LawDampingRayleigh`, `LawThermalExpansion`, `LawPlasticityJ2`, `LawViscoelasticMaxwell`); a law is not a
material and `AddMaterial` refuses it (it has no `materialType`).

- **Every group exists**, with a default law whose parameters are zero; a group not given keeps it. So a material type
  has a fixed structure: `GetMaterialDefaults(typeName)` shows all of it, and `GetMaterial` returns the same keys for
  every material of a type.
- **The groups are independent**: any solid law combines with any law of the other groups, so there is no type per
  combination of effects. A combination an object cannot compute - J2 plasticity with a hyperelastic law, Maxwell with
  temperature - is refused by the object at `Assemble`, not avoided by the structure.
- **Units**: SI, temperatures in kelvin; the description of each parameter gives its unit.
- A material has no visualization, no output variables and no markers; `print(mbs)` gives the number of materials.
  The graphics materials of the raytracer (`VSettingsMaterial`, `SC.renderer.materials`) share no name with them.

## 3. C++: one class, the dictionary by hand

`CMaterial` is one class for all material types (M12): a material type sets `solidLaw`, each group its law enum and
its parameters. A new law is an enum value with its parameters, a new material type a value of `MaterialSolidLaw`;
the Python classes may change - a law renamed, split, added - while the C++ form stays. `CMaterial` is not bound to
Python.

`MainMaterial` holds the name and the type string (`'SolidBasic'`, ...) and converts:

- `SetWithDictionary(d)`: a key not given keeps its value; a group is a dict with `lawType` and its parameters; an
  unknown key, an unknown law or an invalid value (a negative modulus, a Poisson's ratio outside (-1, 0.5)) is refused
  with the material and the key named; increments the change counter.
- `GetDictionary()`: the dict of the type - the dict `GetMaterial` returns, a copy, and the dict the Python class
  converts to (`dict(MaterialSolidBasic(...))`), `{'materialType': 'SolidBasic', 'name': ..., 'density': ...,
  'youngsModulus': ..., 'poissonsRatio': ..., 'damping': {'lawType': 'DampingRayleigh', 'alpha': ..., 'beta': ...},
  ...}`.
- `GetParameter`/`SetParameter` by a path, `'youngsModulus'` or `'damping.beta'`.

`mbs.AddMaterial` takes the class or the dict; an empty name gives `material<n>`, a name must be unique;
`DeleteMaterial` removes it and renumbers the default names as the other items do - an object that still names a
removed number is refused at the next `Assemble` (`CheckSolidMaterial`). The C++ side is written by hand, the Python
side generated; `materialItemsTest.py` keeps the two in agreement.

**Computation.** The laws are free functions on `CMaterial`, switching on the law: `MaterialSolid::Stress(material, F,
S, D, computeTangent)` and `StrainEnergyDensity` for the solid law (closed form for St. Venant-Kirchhoff, through the
derivatives of $\psi(I_1, I_2, I_3)$ for Neo-Hooke and Mooney-Rivlin), `MaterialNumberOfHistoryVariables` for the
history per integration point: 7 for J2 (the plastic strain in Voigt form and the equivalent plastic strain), 6 per
Maxwell branch (at most 8), `numberOfHistoryVariables` of the user law; the elements bound their buffers by
`materialMaxHistory`. The return mapping and the Maxwell update are in the element kernel
(`SolidTetrahedronKernel.h`), which calls the solid law.

## 4. Active groups and the change counter

**Active** (M8): a group is considered by its users only if active, by the rule each law declares in its definition -
its defining parameters, any or all of them non-zero: the solid law of `SolidBasic` and `SolidNeoHooke` if
`youngsModulus` is non-zero (a Poisson's ratio of 0 is valid), `SolidMooneyRivlin` if `c10` or `c01` is, `SolidUser` if
it has a `stressUserFunction`; Rayleigh damping if `alpha` or `beta` is; thermal expansion if its `coefficient` is; J2
if `yieldStress` is; Maxwell if a branch has a shear modulus. The rule is applied by the one C++ function
`MaterialIsGroupActive(material, group)`, which the objects call; it is not part of the Python interface, and the
generated page and the docstring of each type and law state its rule (`materialEmitter.ActiveText`). An object checks at `Assemble` that the
groups it needs are active and refuses with the object, the material and the group named.

**Looked up, with a change counter** (M5): an object keeps the material number and fetches the `CMaterial` when it
evaluates, as a marker fetches its node. `changeCounter` is incremented by every `ModifyMaterial` and
`SetMaterialParameter`; an object that precomputes from the material - the constant mass matrix, the stiffness of
`linearKinematics`, $\mathbb{D}_0$, the constants of the integration points - stores the material number and the
counter it computed them with and recomputes when either differs (`CObjectSolidFEM`, `CObjectSolidTetrahedron`). The
check is two integer comparisons in the serial part before a residual, never in a parallel region; a material changed
in a `preStepUserFunction` acts in the same step. `ModifyMaterial` therefore does not call `SystemHasChanged`.

## 5. The generated side

`definitions/itemDefsMaterials.py` lists the material types first, then the laws, as `MaterialDefinition(className,
members, overallDescription, active, ...)`: a class name starting with `Material` is a type, its type name the class
name without `Material`; one starting with `Law` is a law and names its `group`; `active = ('any' or 'all',
[parameters])` is the rule of section 4. A `MaterialParameter` with a `group` holds a law, its type the class of the
default law; one with `userFunction` is a user function with its own type `PyFunction<Class><Parameter>`, as for the
items.

`materialEmitter.py` writes, for `exudyn.itemInterface`, one class per type and law (the laws first, as the types
create them as defaults) with the defaults, `__iter__` giving the dict and `__repr__`; the pages of the reference
manual under the kind *Materials* (`itemKindDefinitions.py`), one per type and law, with the activation rule; and the
symbolic user functions of `MaterialSolidUser`, which `itemHeaderEmitter.py` and `itemInterfaceEmitter.py` record with
those of the items. The descriptions follow `definitions/README.md`, *Writing a description*.

## 6. Beam and plate sections

`BeamSection`, `BeamSectionGeometry` and `PlateSection` are hand-written C++ classes in
`src/Main/StructuralElementsDataStructures.h` (the pure data, used in the computation and the drawing), with their
Python classes in `src/Pymodules/PyStructuralElements.h`, bound through `definitions/pybindStructuralElements.py`
(the members as properties with the matrix conversions, a constructor with keyword arguments, `GetDictionary` /
`SetDictionary` - an unknown key raises -, pickling, copies, the constructor call as `__repr__`) and documented on the
page *Structural element data* of the Python-C++ interface (#3736).

| class | members | taken by |
|---|---|---|
| `BeamSection` | `stiffnessMatrix` and `dampingMatrix` (6 x 6, of $\varepsilon_x, \gamma_y, \gamma_z, \kappa_x, \kappa_y, \kappa_z$ and their rates), `massPerLength`, `inertia` (3 x 3) | `sectionData` of ObjectANCFBeam and ObjectBeamGeometricallyExact (C++ parameter); of the item classes of the cables and 2D beams |
| `BeamSectionGeometry` | `crossSectionType` (Polygon, Circular, Tube), `crossSectionRadiusY` (the outer radius of a tube), `crossSectionRadiusZ`, `innerRadius`, `polygonalPoints` | `sectionGeometry` of the visualization of the 3D beams; `BeamSectionFromMaterial` |
| `PlateSection` | `thickness` (1, 4 or 12 values), `density`, `strainCoefficients`, `curvatureCoefficients` (lists of 3 x 3), `massProportionalDamping`, `stiffnessProportionalDamping`, `bendingStiffnessProportionalDamping` (negative: that of the membrane) | `sectionData` of the item class of ObjectANCFThinPlate; `plateSection` of `shells.ShellMesh` |

- **The 3D beams** convert a `BeamSection` into their parameters in `MainObject...::SetInternalBeamSection`; the
  ANCF beam uses only the diagonals and refuses off-diagonal entries. The couplings of an eccentric centroid or shear
  centre are entries of the 6 x 6 matrices; the damping is $\mathbf{D}$ of the strain rates, with no extra
  stiffness-proportional factor.
- **The beams with scalar parameters** - ObjectANCFCable, ObjectANCFCable2D, ObjectALEANCFCable2D,
  ObjectBeamGeometricallyExact2D - and ObjectANCFThinPlate take `sectionData` in their item class only (#3737): the
  map is declared per parameter in `itemDefsObjects.py` by `fromSection` - a member (`'massPerLength'`), an entry
  (`'stiffnessMatrix[5][5]'`), or a list of entries that must be equal (the two bending stiffnesses of the 3D cable) -,
  `itemInterfaceEmitter.py` writes the filling (`_ParametersFromSection` of `exudyn.itemInterface`) and
  `itemDocsEmitter.py` the map on the item page. Exactly one way: the section with all section parameters None, or the
  parameters, those not given at their defaults; a section with a parameter, unequal entries and a coupling between
  entries the object uses separately raise a ValueError. The dict of the item, and so `GetObject`, keeps the scalars;
  a 2D beam ignores the out-of-plane entries.
- **The generators** `beams.GenerateBeamElementsAlongLine` and `GenerateBeamElementsAlongCurve` take `beamSection`
  and `beamType`: the section fills a copy of the template, or a beam of `beamType` without one; `ShellMesh` takes a
  `plateSection` of one thickness instead of the material parameters (#3739).
- **The geometry** draws a Tube as its outer and inner surface with the end rings and a Circular section as its circle
  or ellipse, with `general.circleTiling` segments (#3735); no contact reads it - the tube contacts have their own
  radii.

**Where material and geometry meet** (`exudyn.materials`, #3740): `BeamSectionFromMaterial(material, sectionGeometry)`
takes a linear elastic material (`MaterialSolidBasic` or its dict) and gives
$\Cm = \mathrm{diag}(EA, kGA, kGA, GJ, EI_y, EI_z)$, $\mathbf{D} = \beta\Cm$ from the Rayleigh $\beta$ of its damping
($\alpha$ is mass-proportional and belongs to the object), $\rho A$ and the inertia
$\mathrm{diag}(\rho(I_y + I_z), \rho I_y, \rho I_z)$, with $I_y$ the integral of $z^2$:

| geometry | $A$, $I_y$, $I_z$ | torsion constant $J$ | shear correction $k$ |
|---|---|---|---|
| polygon (`RectangularSection` or `polygonalPoints`) | by the edges (Green's theorem); the centroid must be at the axis and $y, z$ the principal axes, else refused | rectangle along the axes: Saint-Venant's series to 0.5 %; else $A^4/(4\pi^2 I_p)$ | rectangle $10(1+\nu)/(12+11\nu)$ (Cowper); else 5/6 |
| circle, ellipse (`CircularSection`) | closed form | ellipse (Saint-Venant), exact | Cowper's of the tube with inner radius 0 |
| tube (`TubeSection`) | closed form | exact | Cowper |

`PlateSectionFromMaterial(material, thickness)` gives the coefficients $\Dm_b h$ and $\Dm_b h^3/12$ with the
plane-stress matrix $\Dm_b$ of `PlaneStressMatrix`, which `ShellMesh` uses as well, and the damping factors from the
Rayleigh $\alpha$, $\beta$.

## 7. Standard materials and the FEM interface

`StandardMaterial(materialName, groups=None, name=None)` returns a `MaterialSolidBasic` from `standardMaterialData`,
one dict per material with a set of values per group (today `solid`: density, Young's modulus, Poisson's ratio,
nominal values at room temperature): the density always, the groups selected by `groups` - a physics (`'mechanical'`,
`'thermal'`) or a group (`'solid'`, `'thermalExpansion'`), None for all the database has; a selected group without data
raises. A further group is a column set of the dict and an entry of `_groupsOfPhysics`.

The functions of `exudyn.FEM` that need a material take a material item, its dict, `{elementSet: material}` for
several regions, and a material number where they know the `mbs` (M11) - [femPackage.md](femPackage.md) section 4.

## 8. Decisions

| # | decision |
|---|---|
| M1 | One material with groups by physics, not one item type per combination of laws. |
| M3 | Beams and plates on `BeamSection` and `PlateSection`, computed from a material by the helpers of `exudyn.materials`; the material has no section groups. |
| M5 | Looked up by number, with a change counter that makes objects recompute their precomputed constants. |
| M8 | Each law declares its activation rule, applied by one C++ function, not exposed to Python. |
| M9 | The dict is the interface of the material, as for all items; `GetMaterial` returns a copy. |
| M11 | `FEMinterface` takes a material number only where it knows the `mbs`, a material or its dict everywhere. |
| M12 | The Python classes are the interface and may change; inside, one C++ class `CMaterial` with a law and parameters per group, not bound to Python. |
| M13 | A database of standard materials, `MaterialName`, the selection of groups. |
| M14 | Material types named by their solid law, item classes as the object types are, the other groups as structure parameters; no general class `Material`, which would bind the models to today's structure. |
| R2 | A section and a scalar section parameter both given are refused: either the section, or the parameters. |
| R4 | `BeamSection` has no stiffness-proportional damping factor: its `dampingMatrix` holds the damping of each deformation rate. |

The numbers are those the code and the issues cite; groups independent of each other, as the materials of Abaqus,
CalculiX and Code_Aster have them, because a card per combination of laws (LS-DYNA) combines badly.
