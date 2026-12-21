# Tire and road

A design note for a tire force element and the road models, the basis of vehicle dynamics in Exudyn. Python helpers in
a new `exudyn.vehicle` (section 4). Deformable ground (soil, snow) is in [multiContact.md](multiContact.md) section 12;
its height field and the road grid here are one implementation.

*Sources: B1 and B1-Road of ExudynFeatureSpecs_AnalysisAndObjects_revised.md; the maintainer's list of 2026-12-21.*

## 1. What exists

`ObjectConnectorRollingDiscPenalty` (a disc on a plane with friction, no slip-based force law) with
`CreateRollingDiscPenalty`; `ObjectContactConvexRoll`; `ObjectJointRollingDisc`; the car models of the test models
(`carRollingDiscTest.py`); `ComputeLinearizedMotion` (steady motions, nonholonomic), `ComputeLinearStateSpace`,
`ComputeFrequencyResponse`, `ComputePSDResponse`, `ComputeISO2631Comfort` of `exudyn.analysis` (ride comfort from a road
PSD). Missing: a tire force law from slip, roads other than a plane.

## 2. `ObjectConnectorTire`

Connector (force element) between road and wheel.

| marker | meaning |
|---|---|
| `markerNumbers[0]` | road: rigid marker on ground (road frame, z up) |
| `markerNumbers[1]` | wheel: rigid marker in the wheel centre; wheel axis = `wheelAxis` in the marker frame |

**Modelling**

1. **Contact point** (phase 1 plane, phase 2 the road of section 3): wheel centre $\pv_c$, axis $\av$; direction to the
   ground $\dv = \av\times(\nv\times\av)$ normalized; contact point $\pv = \pv_c + R_0\dv$, deflection
   $\delta = R_0 - h$. Contact frame $\ev_x = \av\times\nv$, $\ev_y = \nv\times\ev_x$, $\ev_z = \nv$.
2. **Normal force**: $F_z = \max(0, c_z\delta + d_z\dot\delta)$ (optionally progressive), lift-off for
   $\delta \le 0$, never pulling.
3. **Slip quantities** from the contact point velocity and the rolling velocity $V_r = \omega_a R_e$ ($R_e$ the
   effective rolling radius, default $R_0 - \delta/3$): $\kappa = -(v_x - V_r)/\max(\lvert v_x\rvert, v_{low})$,
   $\alpha = \mathrm{atan}(v_y/\max(\lvert v_x\rvert, v_{low}))$, camber $\gamma$, turn slip from $\omegav\cdot\nv$.
4. **Force law** (`tireModel`):
   - `Linear`: $F_x = C_\kappa\kappa$, $F_y = -C_\alpha\alpha$, friction circle $\lvert\Fv\rvert \le \mu F_z$;
   - `Fiala`: brush model with $C_\kappa$, $C_\alpha$, $\mu_0$, $\mu_1$, combined slip, aligning moment, rolling
     resistance $M_y = -c_{rr}F_zR_0\,\mathrm{sign}(\omega)$;
   - `MagicFormula`: Pacejka (PAC2002 / MF 5.2, steady state), pure slips $Y = D\sin(C\,\mathrm{atan}(Bx -
     E(Bx - \mathrm{atan}(Bx)))) + S_V$, combined slip by the weighting functions, moments $M_x$, $M_y$, $M_z$;
     coefficients from a `.tir` file;
   - `RigidWheelSoil`: the Wong-Reece integrals of a rigid wheel on soil (from [multiContact.md](multiContact.md)
     12.1), no grid.
5. **Relaxation** (optional, `relaxationLengths`): two ODE1 states, $\sigma_\kappa\dot u + \lvert v_x\rvert u = v_{sx}$,
   $\sigma_\alpha\dot v + \lvert v_x\rvert v = v_{sy}$; transient slips $\kappa' = u/\sigma_\kappa$,
   $\alpha' = \mathrm{atan}(v/\sigma_\alpha)$ (the `NodeGenericODE1` pattern of the hydraulic actuator).
6. **Forces** at the contact point, transferred to the wheel marker with the lever arm; reaction on the road marker.

| parameter | type | default | meaning |
|---|---|---|---|
| `wheelAxis` | Vector3D | `[0,1,0]` | in marker 1 (cf. `discAxis`) |
| `planeNormal` | Vector3D | `[0,0,1]` | for `roadType='Plane'` |
| `unloadedRadius` | PReal | - | $R_0$ |
| `width` | UReal | 0 | graphics and phase-2 contact |
| `verticalStiffness`, `verticalDamping` | UReal | - | N/m, N s/m |
| `tireModel` | enum `TireModel` | `Fiala` | `Linear`, `Fiala`, `MagicFormula`, `RigidWheelSoil` |
| `slipStiffness` | Vector2D | - | $[C_\kappa, C_\alpha]$ |
| `frictionCoefficients` | Vector2D | - | $[\mu_0, \mu_1]$ |
| `rollingResistance` | UReal | 0 | $c_{rr}$ |
| `magicFormulaCoefficients` | Vector | `[]` | fixed order (table in the description), from `.tir` by Python |
| `relaxationLengths` | Vector2D | `[0,0]` | 0 = steady state |
| `lowSpeedVelocity` | PReal | 0.1 | $v_{low}$ |
| `nodeNumbers` | ArrayNodeIndex | `[]` | NodeGenericODE1 (2) for relaxation |
| `frictionScalingUserFunction` | UserFunction | 0 | $(mbs, t, itemNumber, \pv) \to$ μ factor (μ-split, wet patches) |

Outputs: `Force`, `Torque` (contact frame), `Position` (contact point), `VelocityLocal` (the slip velocity in the contact
frame); $\kappa$, $\alpha$, $\gamma$ and $F_z$ as named components of `Info` ([featurePlan1.16.md](featurePlan1.16.md) D4).

Tests: a steady-state tire test rig (prescribed slip and slip angle, against the MF formulas in Python); a quarter car
(eigenfrequencies, with `ComputeLinearStateSpace` / `ComputeFrequencyResponse`); steady circular driving (single-track
limit, from `carRollingDiscTest.py`); relaxation: the step response of the lateral force.

## 3. Road

**Recommended**: the road as a parameter of the tire, so that the contact point is found in C++ without indirection;
alternative: a `MarkerRigidSurface` as the road, reusing the surface evaluation of RG17 instead of a grid (decision
V2).

| parameter | meaning |
|---|---|
| `roadType` | enum `Plane`, `RegularGrid`, `UserFunction` |
| `roadGrid` | heights $[n_u, n_v]$ over a regular grid |
| `roadGridOrigin`, `roadGridSpacing` | Vector2D |
| `roadHeightUserFunction` | $(mbs, t, itemNumber, x, y) \to [z, \partial z/\partial x, \partial z/\partial y]$ |

- Height and normal bilinear (phase 1) or bicubic (phase 2); outside the grid the boundary value.
- Phase 1 single-point contact; phase 2 an envelope over several support points along $\ev_x$ (the simplified 2D
  enveloping of obstacles).
- Python: `RoadGridFromFunction`, `RoadGridFromISO8608(roadClass, length, width, du, seed)` (roughness from the ISO 8608
  PSD; shared with the road PSD of `exudyn.analysis.comfort`), `ReadOpenCRG(fileName)` (ASCII CRG, pure Python).
- The grid is the same code as the terrain height field of [multiContact.md](multiContact.md) 12.1 (one
  implementation, two users).

## 4. Python: `exudyn.vehicle`

- `ReadTirePropertyFile(fileName)` (TeimOrbit `.tir`: `[MODEL]`, `[DIMENSION]`, `[VERTICAL]`,
  `[LONGITUDINAL_COEFFICIENTS]`, ...) → dict and coefficient vector;
- `CreateTire(mbs, wheelMarker, roadMarker, tireProperties, ...)` (a MainSystem extension like
  `CreateRollingDiscPenalty`);
- the road helpers of section 3;
- vehicle builders: `CreateQuarterCar`, a simple four-wheel vehicle (chassis, suspensions as spring-dampers or
  joints, steering), driver models (speed and path controllers) - small, for the tests and examples;
- the rail helpers of [wheelRail.md](wheelRail.md) as `exudyn.vehicle.rail`.

Graphics: a torus at the wheel, force arrows at the contact point. **Data**: no third-party `.tir` files in the
repository (licence); a self-parametrized example tire.

## 5. Levels of detail

| level | what | where |
|---|---|---|
| handling | steady-state MF + relaxation lengths | this note, phase 1 |
| ride, small obstacles | enveloping over the contact patch, bicubic road | this note, phase 2 |
| comfort, obstacles, high frequencies | belt dynamics (rigid ring model, SWIFT-like; flexible ring, FTire-like) | [advancedFeatures.md](advancedFeatures.md) |
| off-road | `RigidWheelSoil` (no grid); the wheel on the deformable height field | here and [multiContact.md](multiContact.md) 12.1 |

## 6. Open decisions

| # | question | recommendation |
|---|---|---|
| V1 | the tire level: steady-state MF + relaxation sufficient for now; belt dynamics later | yes |
| V2 | road as tire parameters or as `MarkerRigidSurface` | tire parameters (speed, simplicity); the surface marker as a later road type |
| V3 | `exudyn.vehicle` with `rail` inside, terrain helpers in `exudyn.terrain` | yes |
| V4 | which MF version first (PAC2002 / MF 5.2 as the widest `.tir` format; MF 6.x later) | MF 5.2 |
