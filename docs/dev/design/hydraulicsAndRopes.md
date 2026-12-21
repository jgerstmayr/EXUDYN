# Hydraulics and ropes: actuators, networks, reeving

A design note for the hydraulic items and the rope items: the extensions of `ObjectConnectorHydraulicActuatorSimple`,
a new full actuator `ObjectConnectorHydraulicActuator` with a telescopic cylinder, lumped hydraulic network items, and
the extensions of `ObjectConnectorReevingSystemSprings` up to a multi-span rope with sheave rotations. Python helpers
in a new `exudyn.hydraulics` (section 6).

*Sources: sections 2-4 of jointHydraulicReevingExtensions.md (2026-12-03, release 1.14.6), the maintainer's list of
2026-12-21, T5 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md (CreateHydraulicCylinder). Section 1 of
jointHydraulicReevingExtensions.md (GenericJoint) is in [machines.md](machines.md) section 5.*

## 1. What exists

`ObjectConnectorHydraulicActuatorSimple`: a double-acting cylinder between two position markers; length $L$, stroke
$s = L - L_o$, force $f = -p_0A_0 + p_1A_1 + d\,\dot s$ along the axis; two pressures in a `NodeGenericODE1` with

$$
\dot p_k = \frac{K_{k,\mathrm{eff}}}{V_k}\Big(\mp A_k\,\dot s + A_{v,k}\,Q_n\,\mathrm{sqrts}(\Delta p_k)\Big),
$$

valve openings $A_{v,k}\in[-1,1]$ towards system or tank pressure (parameters, changed in a PreStepUserFunction),
optional volume-dependent effective bulk modulus (oil, cylinder, hose), analytic Jacobians, and the laminar transition
of the orifice flow below `transitionPressureDifference` (RG1.16.12: consistent flow and Jacobian at a stall). User
items of it: RG12.77. `ObjectGenericDAE` takes algebraic equations on ODE1 coordinates (`constraintMatrixODE1`).

What it lacks (jointHydraulicReevingExtensions.md §2.2): single acting ($A_1 > 0$ required), end stops (with $s < 0$
the volume $V_0 = V_{h,0} + A_0 s$ falls below the hose volume and can become negative), seal friction, leakage, valve
dynamics and a valve input function, separate valve edges, pressure-dependent bulk modulus and cavitation, relief /
check / counterbalance valves, supply dynamics, hydraulic motors, pressure outputs.

## 2. Small extensions of the simple actuator (candidates for 1.15)

| # | extension | how | compatibility |
|---|---|---|---|
| H1 | **single-acting cylinder** | `chamberCrossSection1` may be 0 (`TReal(greaterThan=0)` → `UReal`): the rod-side chamber has no area, its pressure is decoupled (stays at its initial value, no force); the check requires $A_0 > 0$ | old models unchanged |
| H2 | **end stops** (single stage) | stroke limits $0 \le s \le L_s$ as a penalty with stiffness and damping, never pulling, the `impactModel` and the step size recommendation of the contact items; parameters `limitStopsStiffness`, `limitStopsDamping` (0 = off, the current behaviour); a data node for the contact state if switching | default off |
| H3 | **pressure and flow outputs** | the new output types `Pressure` (the two chamber pressures) and `Flow` (the two valve flows) ([featurePlan1.16.md](featurePlan1.16.md) D4); the same in the full actuator and the network items | new outputs only |

H1 and H2 are what "single-acting and one-stroke with limit stops in the simple actuator as well" asks for; H2 also
removes the negative volume (a check with a clear message if the stops are off and the volume falls below a fraction
of the hose volume).

## 3. `ObjectConnectorHydraulicActuator`: the full actuator

A new item; `...Simple` stays compatible and fast. Two markers, chamber pressures (ODE1), optional stage coordinates
(ODE2) and valve states (ODE1), a data node. Parameters grouped:

- **geometry**: `stageCrossSections` (piston side), `stageAnnularSections` (rod side, 0 = single acting),
  `stageStrokes`, `stageMasses`, `offsetLength`, dead volumes;
- **end stops**: stiffness, damping, cushioning length per end and per stage;
- **friction**: Coulomb, static, Stribeck velocity, viscous, pressure coefficient (seal friction grows with pressure);
  regularized or with the bristle model of `CoordinateSpringDamperExt`;
- **leakage**: internal coefficient (between chambers), external coefficient;
- **valve**: `valveOpening` (parameters), `valveUserFunction(mbs, t, itemNumber, p) → openings` (also symbolic);
  optional dynamics: time constant or natural frequency and damping (valve states as ODE1); flow coefficients per edge
  (P-A, A-T, P-B, B-T), overlap / dead band, the laminar transition pressure;
- **fluid**: bulk modulus, optional pressure dependence / air content, vapour pressure (clamp);
- **supply**: system and tank pressure as parameters, or the pressures of network volumes (section 4);
- **outputs**: `Pressure`, `Flow`; stage strokes, hydraulic power and friction force in `Info`.

The gaps of the maintainer's list are covered as follows: pressure outputs by the outputs above (and H3 for the
simple item); pressure limits and relief / check / counterbalance valves by the network (section 4), with a relief
pressure of the supply as the one valve inside the actuator (a parameter, so that a single cylinder needs no network).

### 3.1 Telescopic cylinder

$n$ stages with areas $A_1 > \ldots > A_n$, strokes $s_i\in[0, L_{s,i}]$, total stroke $s = \sum s_i$; single acting
(tippers), double acting, synchronous.

- **Model A** (sequenced, one coordinate): the active stage from the total stroke, $A_\mathrm{eff}(s)$ piecewise
  constant (regularized or switched with a data node). The sequence is assumed, no stage inertia. Small.
- **Model B** (stage coordinates, recommended): each stage its stroke as ODE2 coordinate (with $\sum s_i = L - L_o$ as
  an algebraic equation or eliminated), stage masses, its own force balance with pressure, friction and end stops at
  $0$ and $L_{s,i}$:
  $m_i\ddot s_i^\mathrm{abs} = p(A_i - A_{i+1}) - f_{\mathrm{fric},i} + f_{\mathrm{stop},i} - f_{\mathrm{stop},i+1}$.
  The extension and retraction sequence, the stage impacts and friction come out of the model; volumes exactly
  $V_0 = V_{h,0} + \sum A_i s_i$. Medium.

Model B in the new item, Model A as an explicit option (massless stages without friction would be stiff in B).
Tests: a 3-stage single-acting cylinder under constant load (pressure plateaus $p = F/A_k$), volume balance
($\int Q\,dt = \sum A_i s_i$), synchronous variant, comparison with separate cylinders in series.

### 3.2 Hydraulic motor

The same pressure equations with the displacement $D$, torque $D(p_0 - p_1)$ on a rotation (rigid markers about an
axis, or a coordinate marker), leakage and friction: `ObjectConnectorHydraulicMotor` or an option of the actuator
(decision H-b). Small once 3 exists.

## 4. Lumped hydraulic networks

Instead of an ever larger actuator: small items that mirror the structure of Hopsan, Modelica.Fluid and Simscape
Fluids, each with its own equations, connected through volume pressures.

| item | state / equation | parameters |
|---|---|---|
| `NodeHydraulicVolume` (or a `NodeGenericODE1` with a volume object) | pressure $p$: $\dot p = \frac{K(p)}{V}(\sum Q_\mathrm{in} - \dot V)$ | volume, bulk modulus (pressure-dependent, air content), vapour pressure clamp |
| orifice / throttle | $Q = C_d A\sqrt{2\Delta p/\rho}$ with the laminar transition | area, $C_d$, transition pressure |
| directional valve (4/3, 4/2) | the edges P-A, A-T, P-B, B-T as orifices with the spool position; spool dynamics (ODE1, 1st/2nd order) | flow gain per edge, overlap, spool time constant, input function |
| pressure relief valve | an orifice opening above the cracking pressure, with a regularized characteristic (and hysteresis option) | cracking pressure, gradient |
| check valve | an orifice open for $\Delta p > p_\mathrm{crack}$, smooth | cracking pressure |
| counterbalance / load-holding valve | a check valve with a pilot-opened relief (pilot ratio) | setting, pilot ratio |
| pipe / hose with inertia | flow $Q$ as a state: $\frac{\rho l}{A}\dot Q = \Delta p - R(Q)$ | length, diameter, friction |
| pump | fixed displacement × shaft speed (coupled to a rotation coordinate), or a pressure-flow characteristic; load sensing later | displacement, efficiency |
| accumulator | gas law $p V_g^\kappa = $ const for the gas volume | precharge, volume, $\kappa$ |
| tank, pressure source | fixed pressure | pressure |
| actuators | cylinder (3), telescopic cylinder (3.1), motor (3.2), taking their chamber pressures from volumes | - |

**Coupling and constraints.** A volume's pressure is an ODE1 coordinate; a flow item is a connector on two volume
pressures (`MarkerNodeODE1Coordinate`), adding its flow to the right-hand sides of both. A junction of zero volume (an
incompressible node) would be an algebraic equation $\sum Q = 0$ on ODE1 coordinates: `ObjectGenericDAE` can hold it
(`constraintMatrixODE1`, `NodeGenericAE`), so **NodeGenericODE1 constraints exist**; the recommendation is still a
small volume at every junction (stiff but ODE only), as the hydraulic tools do, and the DAE junction only where the
stiffness hurts. Whether the network items become C++ items, symbolic user items on `ObjectGenericODE1`, or one
`ObjectHydraulicNetwork` that holds a list of components and evaluates them in one loop (fast, one Jacobian block, the
pattern of a small circuit solver) is decision H-c. FMI co-simulation with an external hydraulics tool remains the
alternative for large circuits ([advancedFeatures.md](advancedFeatures.md)).

Tests: a pump against a relief valve (pressure at the cracking pressure), a cylinder held by a counterbalance valve
under load (no drift), accumulator discharge against the gas law, the volume balance over a circuit.

## 5. Ropes: reeving system and multi-span rope

`ObjectConnectorReevingSystemSprings`: one massless rope through rigid markers (sheaves with radius and axis), the 3D
tangents computed, one force $F = EA(L - L_0)/L_0 + DA(\dot L - \dot L_0)/L_0$ constant along the rope (tension only,
regularized), coordinate markers as winches.

### 5.1 Small extensions of the item

1. **Analytic Jacobian**: the length derivative is the sum of the tangent directions at the tangent points (envelope
   property), the geometric stiffness of the spans $F/l_i(\Iv - \ev_i\ev_i^\mathrm{T})$.
2. **Outputs per span**: span lengths, wrap angles, tangent points; sheave resultant forces.
3. **Slack switching** with a data node (tension/slack), the pattern of the contact items.
4. **Efficiency per sheave**: $F_{j+1} = \eta_j^{\pm1}F_j$, with one unstretched length
   $F_0 = EA(L - L_0)/\sum_i c_i l_i$, $c_i = \prod_{j<i}\eta_j^{\pm1}$, the sign from the rope motion over each sheave
   (regularized near zero speed) - the standard of crane design.
5. **Nonlinear stiffness**: a user function or a table $F(\varepsilon)$.

### 5.2 `ObjectConnectorRopeSheaves`: multi-span rope with sheave rotations

Each span its own unstretched length $l_{0,i}$; a sheave rotation $\theta_j$ transports rope between adjacent spans
($\dot l_{0,i} = R_j\dot\theta_j$ in stick); span forces $F_i = EA(l_i - l_{0,i})/l_{0,i}$; at each sheave stick (torque
$R_j(F_{i+1} - F_i)$ on the sheave) or slip with the capstan limit $F_{i+1}/F_i \le e^{\mu\alpha_j}$ (data node for
stick/slip). Gives traction sheaves, sheave inertia, bearing friction, drums with layer-dependent radius. Large; in
[advancedFeatures.md](advancedFeatures.md) for the implementation, with the contact-based ANCF rope as the reference.

## 6. Python: `exudyn.hydraulics`

- `CreateHydraulicCylinder(mbs, bodyA, bodyB, pointA, pointB, bore, rod, stroke, ...)`: both markers, the actuator and
  its node in one call, as the Create functions do; single acting by `rod=bore` or `annular=0`.
- `StaticInitialization(mbs, actuators, ...)`: the pressures of a held pose (the method of
  `HydraulicActuatorStaticInitialization.py`).
- Fluid property helpers: bulk modulus with air content, viscosity (the `machines` viscosity helpers reused).
- The network builder: `HydraulicNetwork(mbs)` with `AddVolume`, `AddValve`, `AddPump`, ... returning the items, and a
  schematic printout.

## 7. Which change as extension, which as new item

| change | extend | new item |
|---|---|---|
| single acting, end stops, outputs of `...Simple` (H1-H3) | yes | |
| telescopic, stage friction, leakage, valve dynamics and input function | | `ObjectConnectorHydraulicActuator` |
| hydraulic motor | | `ObjectConnectorHydraulicMotor` or option |
| circuits: volumes, valves, pump, accumulator, lines | | network items (section 4) |
| reeving: analytic Jacobian, outputs, slack switching, efficiency, nonlinear EA | yes | |
| reeving: sheave rotation, traction, drum winding | | `ObjectConnectorRopeSheaves` |

The new items are written with the connector interface (`ComputeConnectorForceRigidTemplate` / constraint equations
with derivatives), so that their Jacobians come from automatic differentiation as for the other new connectors; the
symbolic user items of RG12.77 serve as references.

## 8. Open decisions

| # | question | recommendation |
|---|---|---|
| H-a | H1 (single acting) and H2 (end stops) in `...Simple` for 1.15 | yes, both small |
| H-b | hydraulic motor as its own item or an option of the actuator | own item, sharing the pressure code |
| H-c | network as separate items, as symbolic user items, or one `ObjectHydraulicNetwork` with a component list | one network object with a component list (one Jacobian block, small items in Python) - to be checked by a prototype as user items first |
| H-d | junctions: small volumes (ODE) or algebraic junctions (`ObjectGenericDAE`) | small volumes by default |
| H-e | the telescopic cylinder by Model B with Model A as option | yes |
| H-f | reeving efficiency in the existing item (approximation), the multi-span item later | yes |
| H-g | "one-stroke with simple as well" | **decided** (maintainer 2026-12-21): end stops and single acting in `...Simple` (H1, H2) |
