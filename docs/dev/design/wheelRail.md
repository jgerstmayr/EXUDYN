# Wheel-rail contact

A design note for the wheel-rail contact and the wheelset helpers, the basis of rail vehicle dynamics in Exudyn. Python
helpers in `exudyn.vehicle.rail` ([tireRoad.md](tireRoad.md) section 4).

*Sources: B2 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md.*

## 1. What exists

Rigid bodies, joints, curve markers (`MarkerRigidCurve`, `MarkerBeamCurve`, RG17) for 3D track curves, the contact
items of curves and surfaces, `ComputeLinearizedMotion` (steady motion, nonholonomic: hunting stability). Missing: a
contact of two profiles with Hertz normal law and creep forces.

## 2. `ObjectContactWheelRail`

Contact connector (penalty/Hertz), one wheel against one rail.

| marker | meaning |
|---|---|
| `markerNumbers[0]` | rail: rigid marker (ground or rail body); x = direction of travel, y = lateral (towards the track centre), z = up |
| `markerNumbers[1]` | wheel: rigid marker in the centre of the wheel disc; axis = `wheelAxis` |

**Modelling**

1. **Profiles**: the wheel profile as a polyline $[y_w, r(y_w)]$ (rotationally symmetric), the rail profile
   $[y_r, z(y_r)]$ in the cross-section; phase 1 a straight rail along x; phase 2 the track from a curve, cant, track
   irregularities by a user function.
2. **Contact search** (2D in the cross-section): per support point of the wheel profile the distance to the rail in the
   vertical plane through the wheel axis, with the lateral displacement and roll of the wheel; local minima are
   candidates (tread and flange), at most `maxContactPoints` (default 2). The yaw angle effect (contact point lead) in
   phase 2; precomputed contact tables (section 3) as a fast alternative.
3. **Normal force**: Hertz $F_n = c_H\delta^{3/2}$, $c_H$ from the principal curvatures at the contact point (rolling
   radius, profile curvatures) and $E$, $\nu$; the semi-axes $a$, $b$ by the Hertz coefficients (complete elliptic
   integrals by AGM in C++); damping only under penetration, or the `impactModel` of the contact items.
4. **Tangential forces** from the creepages $\xi_x$, $\xi_y$, $\varphi$ (`creepModel`):
   - `KalkerLinear`: $F_x = -Gab\,c_{11}\xi_x$, $F_y = -Gab(c_{22}\xi_y + \sqrt{ab}\,c_{23}\varphi)$, $M_z$ (Kalker
     coefficients tabulated over $a/b$ and $\nu$, computed, not copied);
   - `ShenHedrickElkins`: Kalker linear with saturation at $\mu F_n$;
   - `Polach`: closed form with the friction decrease at large creepage ($k_A$, $k_S$, $A$, $B$);
   - `FASTSIM` (Kalker's simplified theory, strip discretization): [advancedFeatures.md](advancedFeatures.md).
5. Forces at each contact point, summed on wheel and rail.

| parameter | type | meaning |
|---|---|---|
| `wheelProfile` | MatrixContainer $[n,2]$ | $(y, r)$, monotonic in $y$ |
| `railProfile` | MatrixContainer $[m,2]$ | $(y, z)$ |
| `wheelAxis` | Vector3D | in marker 1 |
| `nominalRollingRadius` | PReal | reference for the creepages |
| `youngsModulus`, `poissonRatio` | PReal, Real | the same material for wheel and rail (phase 1) |
| `frictionCoefficient` | UReal | μ |
| `creepModel` | enum | `KalkerLinear`, `ShenHedrickElkins`, `Polach` |
| `polachParameters` | Vector | $[k_A, k_S, A, B]$ |
| `normalDamping` | UReal | N s/m |
| `maxContactPoints` | PInt | default 2 |
| `trackIrregularityUserFunction` | UserFunction | $(mbs, t, itemNumber, x) \to [\Delta y, \Delta z, \Delta\mathrm{roll}]$ |

**States**: a `NodeGenericData` with the contact point indices of the last step (the start of the search, as the data
node of `ObjectJointCurve` holds its segment), so that the search stays local.

**Outputs**: per contact point position, normal force, creep forces, creepages, semi-axes, frictional work
$T\gamma$ (wear index): position, forces and `VelocityLocal` (slip velocity) as output types, creepages,
semi-axes and wear index as named components of `Info` ([featurePlan1.16.md](featurePlan1.16.md) D4) - per contact point by
an index, or as vectors.

## 3. Python: `exudyn.vehicle.rail`

- `CreateWheelset(mbs, ...)`: axle as a rigid body + 2 contacts;
- `ComputeContactTable(wheelProfile, railProfile, gauge, lateralRange, nPoints)` → rolling radius difference,
  contact angle, equivalent conicity (for analysis, and as the fast contact alternative);
- `ParametricWheelProfile(...)`, `ParametricRailProfile(...)` (cone + flange, circular arcs) and a loader for user
  profiles. S1002/UIC60 coordinates are not checked in without clarifying the licence.
- Bogie and car builders (primary and secondary suspension as spring-dampers) for the examples.

## 4. Tests

(a) kinematic hunting (Klingel): wavelength $\lambda = 2\pi\sqrt{r_0 s/(2\gamma_e)}$ at low speed; (b) a static
wheelset: contact forces = weight, the contact on the tread; (c) creep force curves against the formulas in Python;
(d) the critical speed of a wheelset with `ComputeLinearizedMotion`; the Manchester benchmarks optional.

## 5. Open decisions

| # | question | recommendation |
|---|---|---|
| R1 | rail inside `exudyn.vehicle` (`vehicle.rail`) or its own `exudyn.railway` | inside vehicle |
| R2 | contact search online (2D per step) or from precomputed tables, or both | both: online as default, tables as option |
| R3 | profile data: parametric profiles only, user files for the standard profiles | yes |
| R4 | priority: wheel-rail is the largest of the vehicle items and has the fewest users so far - after tire and road | yes |
