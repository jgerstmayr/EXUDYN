# Materials: what is open

A design note of the open part of revision2026c step RG22.3: the heat equation of the solid with the groups
`thermalConduction` and `thermalCapacity` (revision1.15 step RG15.2), and the further groups and types not yet planned. The material
items as built - `CMaterial`, `MainMaterial`, the generated classes, the groups `damping`, `thermalExpansion`,
`plasticity`, `viscoelasticity`, the activation rule, the change counter, the sections and the standard materials, the
decisions M1-M14 - are in [internals/materials.md](../internals/materials.md); the solid elements that use them in
[internals/solidTetrahedra.md](../internals/solidTetrahedra.md).

## 1. The groups of the heat equation

| group (parameter) | law | parameters | active if |
|---|---|---|---|
| `thermalConduction` | `LawThermalConduction` | isotropic conductivity k [W/(m K)] | k non-zero |
| `thermalCapacity` | `LawThermalCapacity` | specific heat c [J/(kg K)] | c non-zero |

As every group: a member of `CMaterial` with its law enum and parameters, converted by hand in `MainMaterial`, a law
class in `definitions/itemDefsMaterials.py` with its activation rule, a value of `MaterialGroup`; the default law with
zero parameters. `standardMaterialData` gets the columns of `thermalExpansion`, `thermalConduction` and
`thermalCapacity` when these laws exist, and `_groupsOfPhysics['thermal']` lists them.

## 2. The heat equation of the solid (revision1.15 step RG15.2)

From the design of the tetrahedra (2026-11-14):

- temperature as unknowns: a NodeGenericODE1 with one coordinate per mesh node (the corner nodes for TET10, or all
  nodes), the heat equation rho c T_t = div(k grad T) + Q in the reference configuration as ODE1 rows of the object,
  with the capacity and conduction matrices of the same shape functions and integration points; the coupling
  Jacobians ODE2-ODE1 (`ComputeJacobianODE2_ODE1`) and ODE1-ODE2; the thermoelastic heating -T beta_T tr(E_t) and the
  plastic dissipation as sources. It makes the solid the first body with ODE2 and ODE1 coordinates.
- Today the temperature of the solid is prescribed per node (`temperature` of ObjectSolidFEM and
  ObjectSolidTetrahedron) and enters through `thermalExpansion`, F = theta F_e with theta = 1 + alpha_T (T - T_0); the
  heat equation makes it a coordinate instead.
- The thermal and the mechanical time scales differ by orders of magnitude; the coupled systems of revision1.15 step RG5.10 (one
  subsystem thermal with a large step) are the alternative to one monolithic system.
- Convection and radiation on surface faces, as the surface pressure is (`pressureFaces`).
- The same route serves a piezoelectric solid (the electric potential as nodal unknowns, the coupling from the
  material); a field in space around moving bodies is a formulation of its own (decision D2 of the tetrahedra).

## 3. Further, not planned

| group or type | content | user |
|---|---|---|
| `MaterialSolidOrthotropic` | 9 constants and the axes | solid elements |
| `damage` | a scalar isotropic damage law | solid elements |
| damping of beams and plates by the material | `LawDampingRayleigh` beyond the section helpers | beams, plates |
| electrical | piezoelectric (the coupling matrix e, 3 x 6, the permittivity at constant strain), electrical conductivity | a piezoelectric solid |
| magnetic | permeability, remanence | a field formulation (not a solid) |
| fluid | viscosity, bulk modulus, density; a material type without a solid law | hydraulics, a fluid formulation |
| `GetMaterial` giving the C++ structure (M9) | instead of the copy; needs setters that increment the change counter | - |
| contact pairings | `frictionPairings` of GeneralContact defined by two materials | GeneralContact |

Not considered: the hydraulic actuator (`oilBulkModulus` and the other data of the hydraulics are too special for a
material) and the rigid body (inertia is not a material; the inertia helpers may take a material for the density).
