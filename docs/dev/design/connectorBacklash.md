# Backlash in ObjectConnectorCoordinateSpringDamperExt: gears and drives with play

A design note, 2026-12-03, a concept for the maintainer - not yet a step or an issue. The question: is
`ObjectConnectorCoordinateSpringDamperExt` suitable for a backlash (play) in a gear or a drive, which parameters it
would need, whether the data coordinates and the PostNewton switching of its limit stops can be reused, and which
alternatives exist. Section 1 lists the uses of today, 2 the model, 3 what the item does already, 4 the proposal, 5
the alternatives, 6 the recommendation, 7 the decisions, 8 the tests. It complements the joint axes of itemHandles.md,
section 4, where the same item carries the spring-damper, the PD servo, the limits and the friction of a joint axis.

## 1. The item and its uses today

The item acts on the relative coordinate and velocity of two coordinate markers,

$$q = f_1 q_{m1} - f_0 q_{m0}, \qquad v = f_1 v_{m1} - f_0 v_{m0},$$

with the force (without user function)

$$f = k\,(q - x_{off}) + d\,(v - v_{off}) + f_{friction}(v, \ldots) + f_{limits}(q, v),$$

$$f_{limits} = \begin{cases} k_{ls}(q - s_{upper}) + d_{ls} v & d_{ls,state} > 0 \\
k_{ls}(q - s_{lower}) + d_{ls} v & d_{ls,state} < 0 \\ 0 & \text{else} \end{cases}$$

(src/ImplObjects/CObjectConnectorCoordinateSpringDamperExt.cpp, `ComputeSpringForceRelative`, `ComputeLimitStops`).
The data node (`NodeGenericData`, 3 coordinates) holds the friction mode, the last sticking position and the limit
state $d_{ls,state}$ (the signed penetration, 0 = free). The state is frozen during the Newton iteration, so the force is
piecewise linear and smooth within an iteration; `PostNewtonStep` switches the state, returns the force error of the
switch and recommends the step to the switch (RG4.52); the Jacobian is the local numerical one of the
coordinate connectors (`ConnectorJacobianODE2CoordinateMarkersNumerical`, #3201) with the frozen state, so it is
exact for each branch. The markers can be node coordinates or the joint coordinates of
`MarkerBodiesRelativeRotationCoordinate`/`...TranslationCoordinate` and of `ObjectKinematicTree` nodes.

| use | parameters | files |
|---|---|---|
| spring-damper, offset | `stiffness`, `damping`, `offset`, `velocityOffset` | Examples/coordinateSpringDamper.py, TestModels/coordinateSpringDamperExtVelocityOffsetTest.py |
| PD servo, massless drive | `offset` = set value, `velocityOffset` = set rate, set in a PreStepUserFunction | itemHandles.md 4.1 |
| gear stiffness between two shafts | `factor1` = ratio, `stiffness`, `damping` | Examples/demos/involuteGearGraphics.py |
| regularized friction (explicit solvers, no data node) | `frictionProportionalZone` > 0 | `Robot._AddJointConnectors` (python/exudyn/robotics/roboticsCore.py), Examples/lugreFrictionTest.py |
| bristle stick-slip friction | `frictionProportionalZone` = 0, `stickingStiffness/Damping`, data node | TestModels/coordinateSpringDamperExt.py, explicitSolversPostNewtonTest.py, Examples/massSpringFrictionInteractive.py |
| joint limits | `useLimitStops`, `limitStopsLower/Upper/Stiffness/Damping`, data node | `Robot._AddJointConnectors` (a second item), TestModels/coordinateSpringDamperExtLimitStopStepTest.py, the mini example |
| anything else | `springForceUserFunction` (Python or symbolic) | replaces the whole built-in law, friction and limits included |

## 2. The backlash model

A gear pair or a drive with play of width $b$ (in units of $q$) about a centre $c$: inside the play the teeth do not
touch and only a reduced stiffness $k_b$ acts (0 for free play; a soft preload or the shaft stiffness of a split gear
otherwise); outside, the mesh stiffness $k$. With the gap coordinate $e = q - c$ and the saturation
$\mathrm{sat}(e) = \min(\max(e, -b/2), b/2)$,

$$f_{spring} = k_b\,\mathrm{sat}(e) + k\,\big(e - \mathrm{sat}(e)\big),$$

continuous, piecewise linear, slope $k_b$ inside and $k$ outside; $e - \mathrm{sat}(e)$ is the dead zone. The damping
is $d_b v$ inside and $d v$ outside, or $d_b v$ everywhere plus a contact damping $d_c v$ outside. A force jump
$(d - d_b) v$ at closing is the impact; with $d_c$ linear, the force can pull at opening (the damper sticks),
unless it is clamped so that the contact part never changes sign.

**Gear ratio.** For a motor shaft $\varphi_0$ and a load shaft $\varphi_1$ with ratio $n$
($\varphi_1 = \varphi_0 / n$ without play): $f_0 = 1/n$, $f_1 = 1$, so $q$ and $b$ are load angles; a circumferential
backlash $j_t$ on the pitch circle of radius $r_1$ of the load gear gives $b = j_t / r_1$ (the backlash of
`exudyn.machines.InvoluteGear` is $j_t$). The force is the load torque; the motor sees $f_0 f$, as for every use of
the factors.

**Centre.** Between two shafts, $c$ is constant (normally 0). In a **massless drive** - the item between the ground
and the load, $x_{off}(t)$ the set value of the motor, the stiffness the series of controller and gear - the play
sits between the motor and the load and moves with the set value: $c = x_{off}(t)$.

**Impact at closing.** With the linear contact the coefficient of restitution follows from $k$, $d$ and the reduced
mass; with $d = 0$ the closing is elastic. Hunt-Crossley-like laws (damping proportional to the penetration, no jump,
no pulling) exist in `ObjectContactCoordinate` (`impactModel`, `restitutionCoefficient`), not in this item.

## 3. What the item does already

The limit stops are this model, for a fixed centre: with

| backlash | item parameter |
|---|---|
| $k_b$ | `stiffness` (and `offset` $= c$) |
| $k - k_b$ | `limitStopsStiffness` |
| $c \mp b/2$ | `limitStopsLower`, `limitStopsUpper` |
| $d_b$, $d_c$ | `damping`, `limitStopsDamping` |

the force of section 1 equals $f_{spring}$ of section 2 exactly, with the data coordinate 2 as the contact state of the
flanks (left $<0$, right $>0$), the switching in `PostNewtonStep`, the force error at the switch, the recommended step
to the closing and the frozen-state Jacobian. No new data coordinate and no new code are needed for a gear stage
between two shafts. What is missing:

1. **The play does not move with the offset.** `limitStopsLower/Upper` are absolute values of $q$; for the massless
   drive the user would have to shift them with the set value in the PreStepUserFunction, which is constant during a
   step (MainSystem.md, `SetPreStepUserFunction`) and does not reach the step recommendation.
2. **The limit slot is taken.** Joint limits and play on the same item are not possible; in practice they are on
   different coordinates or in different items anyway (`Robot._AddJointConnectors` already uses a second item for the
   end stops), but the joint axis of itemHandles.md 4.1 then needs two connectors.
3. **The stop damping pulls at opening** ($k_{ls}(q - s) + d_{ls}v$ is not clamped), which makes a closing with high
   damping sticky.
4. **Nobody finds it**: the item page says "limit stop", not "backlash"; there is no example or test of play.

Not suitable today: `springForceUserFunction` replaces the built-in law with friction and limits, so play with
friction needs the built-in law. The description of CASE 2 of the friction reads `frictionProportionalZone != 0`
where the code means `== 0` (also the message of the `CHECKandTHROW` in `ComputeSpringForceRelative`, and the
consistency check reports "dynamicFriction" for the static one) - an issue of its own, independent of the backlash.

## 4. Proposal: the limit stops about the offset (variant V1)

One parameter, default unchanged:

| parameter | type, default | meaning |
|---|---|---|
| `limitStopsRelativeToOffset` | bool, False | if True, the stops are at $x_{off} + s_{lower}$ and $x_{off} + s_{upper}$; the play moves with the set value |

and in the description a section *Backlash* with the table of section 3 (the play $b$, $k_b$, $k$, the gear ratio by
the factors). The code changes: `ComputeLimitStops` adds `offset` to both limits when the flag is set; the step to the
switch in `PostNewtonStep` uses $v - v_{off}$ instead of $v$ in that case (the speed relative to the moving stop, if
`velocityOffset` is the rate of the offset). The data node, its 3 coordinates, the consistency check and the Jacobian
stay as they are. Optional, a decision (7.3): `limitStopsNoTension` - the contact part of the force is clamped to the
sign of the penetration ($\max(0, \cdot)$ at the upper stop, $\min(0, \cdot)$ at the lower), as the contacts do.

**Variant V2, dedicated parameters.** `backlash` ($b$, default 0 = off), `backlashStiffness` ($k_b$),
`backlashDamping` ($d_b$), with `stiffness`/`damping` the mesh values, the play always about `offset`, and a 4th data
coordinate (the flank state) so that play and limits coexist in one item; the check accepts 3 data coordinates without
play and requires 4 with it. Clearer names for the gear user, but 3 more parameters on an item with 23 already (and 3 deprecated names), a
second switching branch in `PostNewtonStep` nearly identical to the limits, and the interplay of two dead zones on one
coordinate to document.

**Interplay** (both variants):

- *PD terms*: `stiffness` and `damping` are $k_b$, $d_b$ inside and act everywhere; in contact the P gain is
  `stiffness + limitStopsStiffness`. For the massless drive with free play ($k_b = 0$) the controller acts only in
  contact - which is the physics of a motor behind play; a D term inside the play (`damping`) damps the load against
  the set rate, which a real motor does not, so `damping` = 0 and `limitStopsDamping` = $d$ is the faithful setting.
- *Friction*: independent of the flank state (coordinates 0 and 1, a bearing friction of the load); stick-slip and
  play switch in the same `PostNewtonStep`, their errors add. Inside free play only friction holds the load.
- *Limits*: V1 needs a second item for the joint limits (fixed, not about the offset); V2 one item.
- *Singular inside the play*: with $k_b = 0$ a coordinate without mass on one side (an intermediate shaft modelled
  without inertia) is singular in the play; documented, $k_b > 0$ small or an inertia.
- *Explicit solvers*: the PostNewton switching runs after the step (explicitSolversPostNewtonTest.py), as for the
  limits.

## 5. Alternatives

| approach | pros | cons |
|---|---|---|
| A. limits as they are (section 3), documentation and a test only | no code | play cannot follow a set value; the stop damping pulls |
| B. `springForceUserFunction`, regularized dead zone, e.g. $e - \mathrm{sat}$ by softplus of width $\varepsilon$ | no code; symbolic user function is fast; no switching, fine for explicit solvers | no state, no step recommendation: the closing needs small steps or a large $\varepsilon$ (a false stiffness inside the play); friction and limits of the item are lost; a Python function is called several times per Jacobian |
| C. two `ObjectContactCoordinate` (one per flank, markers swapped) + a `CoordinateSpringDamper` for $k_b$ | impact models (restitution, Hunt-Crossley), stiffness exponent, its own data node and step recommendation | no `factor0/1`, so no gear ratio between two shafts; the gap is fixed (no moving centre); three items |
| D. a dedicated `ObjectConnectorGear` (ratio, mesh stiffness, backlash, mesh friction/efficiency, transmission error) | the right parameters for gear studies; a load-dependent mesh friction is possible | one more item that duplicates most of this one; worth it only with mesh friction or a varying mesh stiffness |
| E. tooth contact of involute gears (`exudyn.machines.InvoluteGear`, contacts of curves) | the real geometry, the play from the tooth shape | far too expensive for a drive model; a gear study, not a joint |
| F. switch parameters in a PreStepUserFunction | no code | one step late, constant in the step, no error control - discouraged |
| G. `ObjectJointGenericExt` (continuousRotation.md section 4) | the play as one more feature of a driven axis | does not exist; would take over V1 or V2 through the `JointAxis` structure |

## 6. Recommendation

**V1**: reuse the limit stops, add `limitStopsRelativeToOffset`, document the backlash on the item page with the
mapping of section 3, a test model and an example. It reuses data coordinate 2, the switching, the step recommendation
and the Jacobian, costs one parameter and some ten lines of C++, and covers both the gear stage between two shafts
(today already) and the massless drive with a set value. The `JointAxis` of itemHandles.md 4.2 gets a part
`Backlash(width, stiffness, damping)` that maps to the stops of the drive connector and moves the joint limits to a
second connector when both are given - the user code stays the same if V2 or `ObjectJointGenericExt` comes later.
B stays the documented way for explicit solvers that should not switch; D only if mesh friction is requested.

## 7. Decisions for the maintainer

1. **V1** (the limits about the offset, one flag) - or **V2** (`backlash`, `backlashStiffness`, `backlashDamping`
   with a 4th data coordinate, play and limits in one item)?
2. The flag name `limitStopsRelativeToOffset` - or, for V1, a mode `limitStopsCentre` ('absolute', 'offset')?
3. The stop that does not pull (`limitStopsNoTension`, or always for new models)? Or an impact model taken over from
   `ObjectContactCoordinate` (`impactModel`, `restitutionCoefficient`) - more code, a closer impact?
4. `JointAxis` with a `Backlash` part (itemHandles.md 4.2), and an example: a gear stage in
   `Examples/demos/involuteGearGraphics.py` or a new drive model (motor, play, load) with a step response?
5. The description errors of the friction CASE 2 and the check messages (section 3): raise as an issue now?
6. Where the step goes: with the joint axes of itemHandles.md (after its decision 5), or as a step of its own.

## 8. Tests (python/TestModels, each with a checked result)

- **Force law**: a coordinate swept slowly across the play ($q$ prescribed by a `CoordinateConstraint` with offset
  user function), the force output against $k_b\,\mathrm{sat}(e) + k(e - \mathrm{sat}(e))$ at points inside, at both
  edges and outside, for $k_b = 0$ and $k_b > 0$.
- **Free play oscillation**: a mass between the flanks, $k_b = 0$, no damping, initial velocity $v_0$: the period is
  $T = 2b/v_0 + 2\pi\sqrt{m/k}$ and the speed after each closing is $v_0$; with and without the recommended step size
  (as coordinateSpringDamperExtLimitStopStepTest.py).
- **Gear ratio**: two inertias with $f_0 = 1/n$, a reversing motor torque: the lost motion of the load at reversal is
  $b$ (a hysteresis of load angle over motor angle of width $b$).
- **Moving play (V1 flag)**: a massless drive with ramp set value and a constant load torque $\tau$: in steady state
  $e = b/2 + (\tau - k_b b/2)/k$; with the flag off and fixed stops the result differs (the regression of the default).
- **With friction**: the stick-slip friction of the load inside the free play holds it until $|f| > f_{\mu,d} +
  f_{\mu,so}$; switching of both in one step.
- The existing tests of the item (coordinateSpringDamperExt*.py, explicitSolversPostNewtonTest.py) unchanged.
