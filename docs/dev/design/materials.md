# Materials: what is open

A design note of the open part of revision2026c step RG22.3: what remains of the heat equation of the solid after
revision1.15 step RG15.2, and the further groups and types not yet planned. The material items as built - `CMaterial`,
`MainMaterial`, the generated classes, the groups `damping`, `thermalExpansion`, `plasticity`, `viscoelasticity`,
`thermalConduction`, `thermalCapacity`, the activation rule, the change counter, the sections and the standard
materials, the decisions M1-M14 - are in [internals/materials.md](../internals/materials.md); the solid elements that
use them, with the heat equation of the mesh, in [internals/solidTetrahedra.md](../internals/solidTetrahedra.md).

## 1. The heat equation of the solid: what is open

Built (RG15.2): the temperatures of `ObjectSolidFEM` as the coordinates of a `NodeGenericODE1`, for every element type
and across the types and materials of a mesh, conduction, a heat source, convection on faces, the lumped capacity, the
coupling through `thermalExpansion`, analytic sparse Jacobians, one monolithic system. Open:

- the thermoelastic heating $-T \beta_T\, \mathrm{tr}(\dot \Em)$ and the plastic dissipation as sources: they make the
  heat equation depend on the velocities and the history, with the Jacobian blocks ODE1-ODE2 and ODE1-ODE2_t;
- the single elements `ObjectSolidTetrahedron` and `ObjectSolidElement` with a temperature node
  (`CreateSolidElementsFromFEM` refuses a mesh with the heat equation), and one temperature node shared by several
  `ObjectSolidFEM` on common nodes (each object has its own node, so separate objects conduct no heat across their
  interface; a mesh of several materials is one object of `CreateSolidFEM`, which conducts across them);
- radiation on faces (nonlinear in $T$), a prescribed surface temperature (a constraint on ODE1 coordinates) and a heat
  flux load;
- a consistent capacity matrix, which needs an ODE1 mass matrix in the system;
- the cost: `AppendJacobianODE2_ODE1` evaluates the element forces with their Jacobian again, and the ODE1 right-hand
  side runs serially;
- the thermal and the mechanical time scales differ by orders of magnitude; the coupled systems of revision1.15 step
  RG5.10 (one subsystem thermal with a large step) are the alternative to the monolithic system;
- the same route serves a piezoelectric solid (the electric potential as nodal unknowns, the coupling from the
  material); a field in space around moving bodies is a formulation of its own (decision D2 of the tetrahedra).

## 2. Further, not planned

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
