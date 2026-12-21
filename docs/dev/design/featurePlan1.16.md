# Feature plan 1.16: overview

The feature designs for the time after 1.15, collected from three sources into one set of design notes, one per
topic, so that the plan can be made from them. Some small parts may still go into 1.15 (section 4); the notes decide
nothing by themselves - each feature becomes an issue and a plan step when the maintainer accepts it.

*Sources: ExudynFeatureSpecs_AnalysisAndObjects_revised.md (2026-12-05, version 1.14.148) and
jointHydraulicReevingExtensions.md (2026-12-03) in CommonData_git/projects/ExudynInternals/NewFeatures1.15,
the former design note of the contact module (now [multiContact.md](multiContact.md)), the maintainer's list of
2026-12-21. Checked against the repository at 1.14.572.dev1. The plan groups: RG18 (MultiContact), RG31 to RG34
(section 5).*

## 1. The notes

| note | contents | from |
|---|---|---|
| [multiContact.md](multiContact.md) | the contact and accelerator module (RG18): geometry and contact primitives, octree/LBVH, contact laws per material pair, implicit/explicit, CPU/GPU and the GPU backend, special boundaries, particles and rigid bodies as arrays with virtual nodes, SPH, ray casting (lidar), **terrain**: Bekker-Wong height field, DEM soil and snow, soil cutting, material transport, tracks, the excavator | the former contact module note (all of it), T1-T5, the maintainer's list |
| [machines.md](machines.md) | gear meshes in three levels (rigid with mesh forces, flexible with interfaces per tooth side, contact with mode switching), analytical rolling bearings from the literature, drivetrain components (clutch, torque converter, DC motor, differential, planetary set), the remaining joint features, **bolted joints** | B3, B4, B5, B7, jointHydraulicReevingExtensions §1, the maintainer's list |
| [hydraulicsAndRopes.md](hydraulicsAndRopes.md) | single acting and end stops in `...Simple`, the full `ObjectConnectorHydraulicActuator` with the telescopic cylinder, the hydraulic motor, lumped network items, the reeving extensions and the multi-span rope | jointHydraulicReevingExtensions §2-4, the maintainer's list |
| [tireRoad.md](tireRoad.md) | `ObjectConnectorTire` (linear, Fiala, Magic Formula, relaxation, rigid wheel on soil), roads (plane, grid, function, ISO 8608, OpenCRG), `exudyn.vehicle` | B1, B1-Road |
| [wheelRail.md](wheelRail.md) | `ObjectContactWheelRail` (profiles, Hertz, Kalker, Polach), wheelsets, contact tables | B2 |
| [biomechanics.md](biomechanics.md) | the path kernel, Hill-type muscles, ligaments, anatomical joints, models (arm, leg, knee, simple human), OpenSim import, moment arms, static optimization | C1-C6, the maintainer's list |
| [analysisFeatures.md](analysisFeatures.md) | what `exudyn.analysis` lacks: modal properties, ODS, PSD/CSD/transfer functions, durability, assembly, constraint analysis, design of experiments, Campbell of any model, nonlinear FRF, spectrogram and orders; **the FE postprocessing** of superelements on native elements | A4-A13, the maintainer's CHECK |
| [advancedFeatures.md](advancedFeatures.md) | what is large or research-level and not considered now (22 items) | all |

## 2. Done since 1.14 - left out

From the spec file, done or covered: the linear state space, frequency response, PSD response, ISO 2631 comfort,
the modal tools (MAC, modal masses, mode tracking), the Campbell diagram, critical speeds, stability threshold,
unbalance response, nonlinear dynamics (RG13.17, RG13.18); the kinematic solver and inverse dynamics with servo
constraints (RG13.13, RG13.14); FEM and FFRF redesign with stress modes, stiffening, nonlinear reduced bodies,
interfaces (RG15, RG16); surfaces and curves (RG17); CAD geometry (RG30). From the joint analysis: the GenericJoint
servo, PD servo, limits, friction and backlash on joint axes are `JointAxisFeatures`; the velocity level of the
GenericJoint offset is `offsetUserFunction_t`. From the hydraulic analysis: the laminar transition of the valve flow
(`transitionPressureDifference`). The defects named in jointHydraulicReevingExtensions §0 are fixed except the
negative chamber volume without end stops (H2) and the numerical Jacobian of the reeving system.

## 3. Python modules and interfaces

### 3.1 New and extended modules

| module | contents | note |
|---|---|---|
| `exudyn.analysis.durability` (new) | rainflow, damage, equivalent load, stress histories | analysis |
| `exudyn.analysis.modal`, `.linear`, `.rotordynamics` (extended) | `ComputeModalProperties`, ODS, Campbell of any model, nonlinear FRF | analysis |
| `exudyn.signalProcessing`, `exudyn.plot` (extended) | PSD, CSD, transfer functions, spectrogram, orders, waterfall | analysis |
| `exudyn.solver`, `exudyn.processing` (extended) | `SolveAssembly`, constraint analysis; design of experiments, response surfaces | analysis |
| `exudyn.machines` → a package (`gears`, `bearings`, `drivetrain`, `chains`, `bolts`), names re-exported | gear geometry and mesh stiffness, bearing stiffness and life, clutch, differential, planetary set, shafts, bolted joints | machines |
| `exudyn.hydraulics` (new) | `CreateHydraulicCylinder`, static initialization, the network builder | hydraulics |
| `exudyn.vehicle` (new), with `vehicle.rail` | tire files, `CreateTire`, roads, vehicle builders; wheelsets, profiles, contact tables | tireRoad, wheelRail |
| `exudyn.biomechanics` (new), with `.models` | muscles, ligaments, coupled joints, models, OpenSim import, motion files, moment arms, static optimization | biomechanics |
| `exudyn.contact` (new; takes over `exudyn.particles`) | the Python side of MultiContact: materials, laws, shape builders, SDF from meshes, particle generation | multiContact |
| `exudyn.terrain` (new) | soil parameter sets, the cutting force, tracks, the excavator helpers | multiContact 12 |

### 3.2 New C++ items

| item | note | size |
|---|---|---|
| `ObjectConnectorGearMesh` | machines 2.1 | medium |
| `ObjectConnectorRollingBearing` | machines 3.2 | medium |
| `ObjectConnectorBoltedJoint` | machines 6.2 | medium |
| `ObjectConnectorTorqueConverter`, `ObjectConnectorDCMotor` (or user items) | machines 4 | small |
| options of `CoordinateSpringDamperExt`: `frictionScalingUserFunction`, a saturated PD servo; the servo of `JointAxisFeatures` by parameters | machines 4, 5 | small |
| `ObjectConnectorHydraulicActuatorSimple`: single acting, end stops, outputs | hydraulics 2 | small |
| `ObjectConnectorHydraulicActuator`, `ObjectConnectorHydraulicMotor`, the network items | hydraulics 3, 4 | medium-large |
| `ObjectConnectorReevingSystemSprings`: analytic Jacobian, per-span outputs, slack switching, efficiency | hydraulics 5.1 | small-medium |
| `ObjectConnectorTire` (with the road) | tireRoad | large |
| `ObjectContactWheelRail` | wheelRail | large |
| `ObjectConnectorMuscle`, `ObjectConnectorLigament` on one path kernel | biomechanics | medium |
| MultiContact (module, not items), with terrain | multiContact | large |
| `ObjectSolidFEM` linked to a reduced body (inactive, for postprocessing) | analysis 3 | medium |

### 3.3 Common patterns of the new items

- Connectors on **rigid markers**, so the same item works for rigid bodies and for the rigid markers of flexible bodies;
  the connector interface (`ComputeConnectorForceRigidTemplate`, constraint equations with derivatives) gives the
  Jacobians by automatic differentiation.
- Internal states in `NodeGenericData` (switching, contact indices) or `NodeGenericODE1` (activation, current,
  relaxation, pressures); switching connectors recommend a step size and use the `impactModel` of the contact items.
- A **symbolic user item first** where the law is new and the item small (DC motor, network components): it is the
  prototype and later the reference of the C++ item (`userItems.md`, RG12.77).
- Create functions with `createInfo`; descriptions per `definitions/README.md`; a test model per user feature.
- Standards (ISO 6336, ISO 281, ISO/TS 16281, ISO 8608, VDI 2230, Kalker tables) only as formulas and self-computed
  numbers; no third-party data files (tire files, rail profiles, OpenSim models) in the repository.

## 4. Priorities: candidates for 1.15 and for 1.16

1.15 is in its release phase (RG1.17, the performance tests); its candidates are small, self-contained, mostly
Python, each with an analytic test:

| candidate for 1.15 | note | size |
|---|---|---|
| H1 single-acting `HydraulicActuatorSimple` ($A_1 = 0$) | hydraulics 2 | small |
| H2 end stops of `HydraulicActuatorSimple` (fixes the negative volume) | hydraulics 2 | small |
| A8 `ComputePSD`, `ComputeCSD`, `EstimateTransferFunction` | analysis | small |
| A11 `analysis.durability` | analysis | small |
| A4 `ComputeModalProperties` | analysis | small |
| B4e `CreateDifferential`, `CreatePlanetaryGearSet` (rigid) | machines 4 | small |
| C2 `CreateLigament` (straight, on the spring-damper) | biomechanics 4 | small |
| analysis 3 (a): `ComputeReducedBodyStresses` postprocessing function | analysis 3 | small |

1.16, in the proposed order (the benefit for users first, the large ones started early because they take long):

1. **analysis**: A7, A12, A13, A5, A9, A6; the linked SolidFEM (analysis 3 c).
2. **machines**: gear mesh level 1, clutch scaling (B4a), DC motor (user item), rolling bearing L1, bolted joint for
   rigid parts, load-dependent joint friction, CV joint; gear level 2.
3. **hydraulics**: the full actuator with the telescopic cylinder, the hydraulic motor, `CreateHydraulicCylinder`;
   reeving extensions; the network (prototype as user items).
4. **MultiContact** (RG18): the design decided (RG18.3), primitives, broad phase, explicit particles on the CPU, then
   implicit, boundaries, the GPU; soil cutting (T3 phase 1, Python) may come early since it needs no module.
5. **tire and road**: the tire with plane and grid roads, `exudyn.vehicle`.
6. **biomechanics**: path kernel and muscle, models, OpenSim import.
7. **wheel-rail**: after the tire.

## 5. Plan structure

| group | contents |
|---|---|
| RG13 Advanced solvers (exists) | analysis A4-A13, the FE postprocessing |
| RG18 MultiContact (exists) | multiContact.md including terrain |
| RG31 **Machines** | gears, bearings, drivetrain, joints, bolted joints |
| RG32 **Hydraulics and ropes** | hydraulicsAndRopes.md |
| RG33 **Vehicles** | tire, road, rail |
| RG34 **Biomechanics** | biomechanics.md |

Four new groups (maintainer 2026-12-21).

## 6. Decisions across the notes

| # | question | recommendation |
|---|---|---|
| D1 | the notes into docs/dev/design, multiContact.md replacing the former contact module note | **decided** (maintainer 2026-12-21): done |
| D2 | plan groups as in section 5 | **decided** (maintainer 2026-12-21): four new groups |
| D3 | 1.15 candidates of section 4 | **decided** (maintainer 2026-12-21): H1, H2, C2 and B4e (B4e as functions of `exudyn.machines`, not as `mbs.Create` functions); the steps RG31.1, RG32.2, RG32.3, RG34.1, with the output types as RG32.1 |
| D4 | **output variable types** for the new quantities | **decided** (maintainer 2026-12-21): two new types, `Pressure` and `Flow` (bits 39 and 43, as 40-42 are taken; the user types move up to 44-47). `Pressure` and `Flow` are also given by `ObjectJournalBearing`: its film has no chambers, so `Pressure` is the largest film pressure (its angle stays in `Info`) and `Flow` the side flow, both out of `Info` (#4340, RG32.1). Slip is a velocity, `VelocityLocal` (the slip velocity in the contact frame); every other special quantity (slip ratios, contact state, activation, fibre length, load distribution, ...) is a named component of `Info`, no new type |
| D5 | module names: `vehicle` (with `rail`), `terrain`, `biomechanics`, `hydraulics`, `contact`, `analysis.durability`, `machines` as a package | **decided** (maintainer 2026-12-21): yes |
| D6 | one grid implementation for the road (tireRoad) and the terrain (multiContact 12.1) | **decided** (maintainer 2026-12-21): yes |
| D7 | one path kernel for muscles and ligaments (biomechanics B1) | **decided** (maintainer 2026-12-21): yes |
| D8 | symbolic user items as the first version of small new laws | **decided** (maintainer 2026-12-21): yes |

The decisions of each topic are taken when the topic is started (maintainer 2026-12-21): M1-M7 ([machines.md](machines.md)), H-a to H-g
([hydraulicsAndRopes.md](hydraulicsAndRopes.md)), V1-V4 ([tireRoad.md](tireRoad.md)), R1-R4
([wheelRail.md](wheelRail.md)), B1-B5 ([biomechanics.md](biomechanics.md)), A-1 to A-5 ([analysisFeatures.md](analysisFeatures.md)),
the open questions 1-11 of [multiContact.md](multiContact.md) (they are RG18.3).
