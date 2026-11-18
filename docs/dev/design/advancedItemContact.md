# Rolling and drilling resistance and the bristle stiffness of the contact objects

A design note for #2131 (rolling resistance of the contact objects) and #2097 (a tangential stiffness like the
bristle model of the ANCF contact in ObjectContactSphereTriangle). It evaluates which contact objects get rolling
and drilling (spin, pivoting) resistance and an elastic tangential (bristle) stiffness, how the parameters read, how
they are modelled, and what of the existing data coordinates and post-Newton logic they reuse. GeneralContact does
not get them; its ideas go to [futureContactModule.md](futureContactModule.md), which also takes over #833 (rolling
and pivoting friction of the spheres and triangles of GeneralContact).

## 1. What exists

| object | geometry | friction today | rolling / drilling | state (data node) |
|---|---|---|---|---|
| ObjectContactSphereSphere | sphere - sphere (hollow sphere 1) | `dynamicFriction`, `frictionProportionalZone`: regularized Coulomb, linear below the zone | none | 4 per contact: gap, tangential velocity, impact velocity, plastic overlap |
| ObjectContactSphereTriangle | sphere - triangle, edges, infinite plane | as above, `contactForceUserFunction` | none | 4, as above |
| ObjectContactSphereCylinder | sphere - finite cylinder | as above | none | 3: gap, tangential velocity, impact velocity |
| ObjectContactSphereTorus | sphere - torus | as above | none | as above |
| ObjectContactCylinderCylinder, ConeCone, ConeTriangle, CylinderTriangle, ConvexConvex, PrimitiveConvex (RG9.12, RG9.13) | the primitives, capsules, convex polytopes | as above, through `ContactPrimitiveForce` (`src/ImplObjects/ContactPrimitiveForce.h`, #3320), one or several contact points | none | per contact point |
| ObjectConnectorRollingDiscPenalty | disc - plane | `dryFriction` (two directions), `dryFrictionProportionalZone`, `viscousFriction` | `rollingViscousFriction`: a force $\mu_{rv} \lvert f_n\rvert \vv_{trail}$ against the velocity of the trail point (#926, RG4.24); no drilling | 4: gap, slip direction, ... |
| ObjectContactConvexRoll | polynomial roller - plane | `dynamicFriction`, `staticFrictionOffset`, `exponentialDecayStatic`, `viscousFriction` | none | data node |
| ObjectContactFrictionCircleCable2D | circle - ANCF cable 2D | `frictionCoefficient`, `frictionVelocityPenalty`, **`frictionStiffness`**: the bristle model | none (2D) | 3 per segment: gap, stick/slip, last sticking position |
| ObjectContactCurveCircles | circles - curve in 2D | `dynamicFriction`, `frictionProportionalZone` | none | per segment |
| ObjectContactCoordinate | 1D gap | none | - | gap |
| GeneralContact | spheres, triangles, ANCF cables | `frictionPairings`, `frictionProportionalZone`, `sphereSphereFrictionRecycle` | none (#833) | in the contact module |

What they share: all 3D primitive contacts have a normal force from the penalty or impact law of
`ContactPrimitiveForce` (Hertz exponent, Hunt-Crossley or restitution impact model, adhesion and plasticity for some),
and the same regularized friction: below the relative velocity `frictionProportionalZone` the friction force is
linear in the velocity, $\fv_t = -\mu f_n \vv_t / v_\varepsilon$, above it $-\mu f_n \vv_t/\lvert\vv_t\rvert$. The
data node holds the gap and the tangential velocity of the last post-Newton step, so the contact and the friction
regime do not switch during the Newton iteration. Their markers are rigid-body markers where a rotation is needed
(the sphere contacts use the angular velocity at the contact point if the marker has one).

## 2. Which objects get what

Decided by the maintainer 2026-11-17 (revision2026c step RG4.38): the advanced features only where they are needed
and stay simple; the other contacts get none of them.

| object | rolling resistance | drilling resistance | bristle stiffness | order |
|---|---|---|---|---|
| ContactSphereTriangle | yes (#2131) | yes | yes (#2097) | first, checked by the maintainer before the others |
| ContactCylinderTriangle | about the cylinder axis | no | yes | second (#3546) |
| ContactSphereTorus | yes | yes | yes | later (#3547) |
| ContactCylinderCylinder | about the axes | no | yes | later (#3548) |
| ContactConvexConvex | no: several contact points already resist rolling by their lever arms | no | yes: a body at rest under a tangential load does not slide by the regularization (#3549) | later |
| all other contacts (SphereSphere, SphereCylinder, ConeCone, ConeTriangle, PrimitiveConvex, ConnectorRollingDiscPenalty, ConvexRoll, the 2D contacts) | no | no | no | - |

The bristle stiffness adds data coordinates per contact point (the bristle displacement and the stick flag, 3.4);
the description of each object states its data coordinates with and without it, and the helpers creating the data
node take the size from the object.

## 3. The model

### 3.1 Kinematics at a contact point

With the normal $\nv$ (from body 0 to body 1), the angular velocities $\omegav_0$, $\omegav_1$ (global) and the
relative angular velocity $\omegav_r = \omegav_1 - \omegav_0$:

- drilling (spin): $\omega_d = \nv\tp\omegav_r$,
- rolling: $\omegav_\rho = \omegav_r - \omega_d\,\nv$, tangential.

The sliding velocity at the contact point stays as it is today; rolling without sliding gives $\vv_t = 0$ and
$\omegav_\rho \neq 0$.

### 3.2 Rolling resistance

A torque against the rolling angular velocity, applied with opposite signs to the two bodies:

$$
\tauv_\rho = -\left( \mu_\rho\, r_\rho\, f_n\, \frac{\omegav_\rho}{\max(\lvert\omegav_\rho\rvert,\ \omega_\varepsilon)}
+ d_\rho\, \omegav_\rho \right)
$$

- $\mu_\rho$: the dimensionless rolling resistance coefficient (dry), as $\mu$ for sliding; with the rolling
  radius $r_\rho$ it gives the lever arm $\mu_\rho r_\rho$ (the "coefficient of rolling resistance" in length,
  $e = \mu_\rho r_\rho$, of the literature). $r_\rho$ is the effective radius: $R_0R_1/(R_0+R_1)$ for two spheres,
  the sphere radius against a plane or triangle.
- $\omega_\varepsilon$: the regularization, linear below it, the same scheme as `frictionProportionalZone`. Expressed
  through the velocity, $\omega_\varepsilon = v_\varepsilon / r_\rho$, so the existing `frictionProportionalZone`
  serves for all three (sliding, rolling, drilling) and no new regularization parameter is needed.
- $d_\rho$ [N m s]: a viscous rolling damping; proportional to $f_n$ as in the rolling disc
  (`rollingViscousFriction` gives a force $\mu_{rv} \lvert f_n \rvert \vv_{trail}$) or constant. Proposal: the
  rolling disc form, proportional to the normal force, so that it vanishes without contact and scales with the load:
  $d_\rho = \mu_{\rho v}\, r_\rho^2 f_n$ with $\mu_{\rho v}$ in s/m, which equals `rollingViscousFriction` of the
  disc.
- The torque acts only while the contact acts (as the friction force), and it is limited by the dry part: the
  viscous part is a damping, not a limit.

### 3.3 Drilling resistance

The same form about the normal, with an effective contact patch radius $a$:

$$
\tau_d = -\left( \mu_d\, a\, f_n\, \frac{\omega_d}{\max(\lvert\omega_d\rvert,\ \omega_\varepsilon)} + \mu_{dv} a^2 f_n\, \omega_d \right)\nv
$$

- For a Hertzian contact the patch radius follows from the overlap, $a = \sqrt{r_\rho\,\delta}$, and a uniform
  pressure on a disc gives the dry drilling torque $\tfrac{2}{3}\mu a f_n$ with the sliding coefficient. Two
  options: (a) a user coefficient $\mu_d$ with a given length `drillingRadius` (simple, the length is a model
  parameter like $r_\rho$), (b) $a$ from the overlap and the sliding $\mu$. (b) has no new parameter but is stiff
  and tiny for a penalty contact with small overlap, and zero at first contact. Proposal: (a), with the documentation
  of (b) as a guide to choose the radius.

### 3.4 Bristle stiffness (#2097)

The ANCF circle contact (ObjectContactFrictionCircleCable2D) stores per segment the stick/slip state and the last
sticking position; in stick the tangential force is $f_t = k_t (s - s_{stick}) + d_t v_t$, in slip
$\mu f_n$ in the direction of the velocity, and the post-Newton step moves the sticking position so that the spring
force equals the limit when the contact slips (`frictionStiffness`, `frictionVelocityPenalty`).

For the 3D point contacts the same with vectors:

- state per contact point: the bristle displacement $\uv_b$ (3 components, kept tangential) instead of the scalar
  sticking position, and a stick/slip flag;
- force: $\fv_t = -(k_t \uv_b + d_t \vv_t)$, limited to $\mu f_n$; in slip $\uv_b$ is shortened to $\mu f_n / k_t$
  in the post-Newton step, as the ANCF contact does;
- $\uv_b$ is integrated as $\uv_b = \uv_{b,0} + \Delta t\, \vv_t$ from the start of the step (the data of the start
  of the step and the current velocity), or from the relative position of the material points if the contact stores
  them in body coordinates (exact, no integration error, but needs the material points; the sphere has them by its
  orientation). Proposal: the material points in body coordinates for the sphere contacts, so that a body in stick
  under a constant load stays exactly at rest; the integration for the others.
- After a contact opens, $\uv_b$ is reset to zero.
- Rolling and drilling could get the same bristle form with angles in place of displacements. Such a stiffness is
  not a property of its own: it is the tangential bristle of the contact patch seen at the lever arm, of the order
  $k_\rho \sim k_t\, r_\rho^2$ and $k_d \sim k_t\, a^2$ (the factor differs between the DEM models, section 8). So
  there are no parameters `rollingStiffness` and `drillingStiffness`; if a stick state of rolling and drilling is
  needed (sub-step 6), its stiffness is derived from `frictionStiffness` and the radius ($r_\rho$, `drillingRadius`).
  It is needed only where a body must rest on a slope without creeping, which the regularization alone cannot give
  (with `frictionProportionalZone` a sphere on a slope creeps with the velocity at which the linear zone balances
  the load).
- With $k_t = 0$ the model is today's regularized friction, so existing models do not change.

### 3.5 Parameters

Names consistent across the objects; all default 0 (off), so that no existing model changes:

| parameter | unit | meaning |
|---|---|---|
| `rollingFriction` | 1 | dry rolling resistance coefficient $\mu_\rho$, lever arm $\mu_\rho r_\rho$ |
| `rollingViscousFriction` | s/m | viscous rolling resistance, the torque $\mu_{\rho v} r_\rho^2 f_n \omegav_\rho$; the name of the rolling disc |
| `drillingFriction` | 1 | dry drilling coefficient $\mu_d$ |
| `drillingRadius` | m | the effective radius $a$ of the contact patch for the drilling torque |
| `drillingViscousFriction` | s/m | viscous drilling resistance |
| `frictionStiffness` | N/m | the bristle stiffness of the sliding friction (#2097); the name of the ANCF contact |
| `frictionDamping` | N s/m | the bristle damping; replaces the role of `frictionVelocityPenalty` of the ANCF contact (which keeps its name) |

No `rollingStiffness` or `drillingStiffness`: the stiffness of a rolling or drilling stick state follows from
`frictionStiffness` and the radius (3.4).

`frictionProportionalZone` stays the one regularization; the rolling radius is not a parameter where the geometry
gives it (spheres, cylinders); it is for the rolling disc (`discRadius`).

The rolling disc gets `rollingFriction` beside its `rollingViscousFriction`; `rollingFrictionViscous` is already a
deprecated alias there and stays so.

## 4. Implementation

- **The law**: one function beside `ContactPrimitiveForce` (`ContactPrimitiveTorque`, same header) that takes
  $\nv$, $\omegav_r$, $f_n$, the radii, the regime flags and returns the torque on body 0. Templated on `TReal`
  as the force, so that the automatic differentiation of the local Jacobians (#3201) covers it.
- **The markers**: the torques need rigid markers on both sides (a sphere on a position marker cannot roll). The
  Assemble check refuses the rolling and drilling parameters with a position marker. For the triangle and the plane
  of ground: marker 0 rigid on ground, angular velocity 0.
- **The data node**: the regime of rolling and drilling must not switch in the Newton iteration either, so the data
  block gets the rolling and drilling velocities of the last post-Newton step (two more data coordinates) and, with
  the bristle model, $\uv_b$ (3) and the angles of rolling (2 or 3) and drilling (1). Proposal: the data node size
  depends on the options (`GetDataVariablesSize` from the parameters), checked at Assemble against the
  `NodeGenericData`; `CreateContact...` helpers or the mini examples create the right size. The sizes differ
  between objects today (3 and 4), so a table per object in its description is needed anyway.
- **The post-Newton step**: as today: compute the regimes from the current state, compare with the data, write the
  data, and return the error that makes the Newton restart if a regime changed. The bristle update adds the
  shortening of $\uv_b$ in slip. The `ContactActs` logic of #2848 decides for the torques as for the force.
- **Jacobians**: the analytic local Jacobians of the contact objects do not exist; they are numerical by the marker
  kinematics (#3201). The new terms depend on the angular velocities, so the velocity Jacobian ODE2_t becomes
  non-zero in the rotation coordinates; the local numerical Jacobian covers this without change. The regularized
  dry part is stiff in $\omega$ below $\omega_\varepsilon$ (as the sliding friction), which is the same for the
  step size.
- **Outputs**: the output variables get `TorqueLocal`/`Torque` where missing (the rolling and drilling torque on
  marker 0), and the visualization of `contact.showContactForces` the torque as an arrow (optional).
- **Explicit solvers**: the torques are smooth with the regularization and need no post-Newton state; with the
  bristle stiffness the state is updated in the post-step of the explicit solver as for the other data nodes.

### 4.1 Implemented for ContactSphereTriangle (2026-11-17, #3560)

- `ContactPrimitiveTorque` in `ContactPrimitiveForce.h`, the torque on marker 0 in the sign of the connector forces.
- **Rolling and drilling without data coordinates**, unlike the proposal above: the regularized torque is continuous
  in the angular velocity, so its regime follows from the current angular velocities. The active set of the
  proposal failed at the start: with the data initialized to 0, the first step took the regularized regime of a
  sphere rolling with 10 rad/s, a torque ten times too large, which threw the sphere into sliding, and the
  discontinuous iteration then accepted the slip regime; the sphere lost a third of its speed in that step.
- **The bristle** integrated from the velocity, $\uv_b = \uv_{b,0} + \Delta t\,\vv_t$ (not from the material
  points), with the return mapping to the Coulomb limit; the slip flag in the data node is the active set, 0 (stick)
  for a new contact. Data coordinates 4..7: $\uv_b$ (global) and the slip flag; 8 in all with the bristle, 4
  without. With the bristle the regularized friction is not used.
- Marker 0 must be rigid with rolling or drilling; the requested marker type is generated from the declared
  conditions, which may now name several parameters for one type.
- Refused: drilling without `drillingRadius`, `frictionStiffness` without `dynamicFriction`, the advanced parameters
  with `contactForceUserFunction`.
- Test contactSphereTriangleRollingTest.py: tests 1, 2 (dry and viscous rolling), the drilling test, 3 and 4 (stick
  and slip of a block on four spheres) of section 5; test 5 (the slope) waits for RG4.38.6.

### 4.2 Implemented for ContactCylinderTriangle (2026-11-18, #3546)

- In the shared code of the primitive contacts, `ContactPrimitivePoints.h`, for the items whose parameters have
  `frictionStiffness` or `rollingFriction` (detected at compile time; the other items unchanged).
- **The bristle per contact point**: 4 more data coordinates in the block of each point, after the gap, the
  tangential velocity, the impact velocity and the plastic overlap; block size 3, 4, 7 or 8, the 4 blocks of
  ContactCylinderTriangle 12, 16, 28 or 32 coordinates. The bristle belongs to the number of the point; a change of
  the points (a cylinder tipping onto its cap) starts the bristles anew.
- **Rolling about the axis**: $\tomega_\rho = (\av\tp\tomega_r)(\av - (\av\tp\nv)\nv)$ with the sum of the normal forces
  of the points and their mean normal - zero for a cylinder on its cap, so no drilling; `ContactResistanceFactor` in
  `ContactPrimitiveForce.h`, shared with `ContactPrimitiveTorque`.
- Test contactCylinderTriangleRollingTest.py: dry and viscous rolling ($\frac{2}{3}\mu_\rho g$), the standing
  cylinder spinning without resistance, stick and slip of the cylinder pushed along its axis, the sizes of the data
  node. ContactCylinderCylinder (RG4.38.10) and ContactConvexConvex (RG4.38.11, bristle only) get the parameters on
  the same code.

### 4.3 Implemented for ContactCylinderCylinder and ContactConvexConvex (2026-11-18, #3548, #3549)

- CylinderCylinder: rolling about the axes, $\tomega_\rho = ((\ev_0\tp\tomega_r)\ev_0 + (\ev_1\tp\tomega_r)\ev_1)/(1 + c)$
  with the parts $\ev_i$ of the axes normal to the contact normal and $c = \cos^2(\ev_0, \ev_1)$: the common axis of
  parallel cylinders, the whole rolling part of crossed ones; the effective radius $r_0 r_1/(r_0 + r_1)$, inside the
  hollow cylinder $r_0 r_1/(r_1 - r_0)$. The bristle per contact point, as for CylinderTriangle.
- ConvexConvex: the bristle only; with it the candidates go to the blocks by their point ids instead of deepest
  first, so that a point keeps its bristle (#3349 ordered by depth so that the points in contact take the first
  blocks when there are more than 8 candidates).
- Found on the way: nearly parallel cylinder sides (a tilt of 1e-6 to 1e-3 rad, as in every numerical Jacobian) fell
  back to the cap points, so Newton cycled for a cylinder lying on another (#3571); and the bristle in stick added
  its damping beyond the Coulomb limit, a cylinder pushed above the limit chattered between stick and slip with up to
  60 % more friction (#3572) - the limit now holds for $k_t\uv_b + d_t\vv_t$, also in ContactSphereTriangle.
- Not solved: ConvexConvex, a cube at rest on a box without a load, data node starting apart - Newton fails in the
  first 10 ms with step sizes down to 1e-8, also without the bristle; with a horizontal load, or the data starting
  in contact, it runs.
- Test contactCylinderCylinderRollingTest.py: a cylinder spinning in place on a fixed cylinder (GenericJoint, no
  sliding friction) loses its angular velocity by $\mu_\rho r^* m g/J$ (dry) or exponentially (viscous), also inside
  the hollow cylinder; stick and slip of the cylinder and of a cube on a box.

### 4.4 Implemented for ContactSphereTorus (2026-11-18, #3547)

- The law and the parameters of ContactSphereTriangle: `ContactPrimitiveTorque` with the contact normal from the
  center of the groove circle to the sphere center, the relative angular velocity of the markers and the rolling
  radius $r_S$; the bristle by `ContactPoints::BristleForce` of `ContactPrimitivePoints.h` in data coordinates 4..7.
  The curvature of the groove does not enter the lever arm.
- Found on the way: the post Newton step passed its arguments out of order, so that the friction error of a switch
  between the regimes used the center of the groove circle as the contact force; fixed, as the bristle needs the
  normal force there (ballBearingTest.py changes by 0.2 %). Not fixed: `EGeometry::ProjectInPlane`, used only by
  this contact, subtracts the distance from the plane as a scalar from every component instead of along the normal,
  so that the circle of the groove next to a sphere out of the plane of the torus is wrong (a sphere at the bottom of a
  horizontal groove is pushed sideways).
- Test contactSphereTorusRollingTest.py: a sphere pressed outwards into the groove in the plane of the torus, spinning
  in place without sliding friction: dry and viscous rolling, drilling; a disc with three preloaded spheres: stick and
  creep below the limit torque, slip above it; the data size and the refusals.

## 5. Tests

Analytic, as test models in `python/TestModels`:

1. **A sphere rolling to rest on a plane** (ContactSphereTriangle, `infinitePlane`): with dry rolling resistance
   the rolling deceleration is $a = \mu_\rho g\, r\, m r / (I + m r^2)$, i.e. $\tfrac{5}{7}\mu_\rho g$ for a full
   sphere; the stopping distance $v_0^2/(2a)$ to the penalty and regularization error; with only the viscous part an
   exponential decay of the velocity with the rate $\mu_{\rho v} r^2 m g / (I + m r^2)$.
2. **A spinning sphere stopping** on a plane by drilling resistance: $\dot\omega_d = -\mu_d a m g / I$, linear
   decay to zero in $t = I\omega_0/(\mu_d a m g)$.
3. **Stick under a small tangential load** (#2097): a sphere (or a block of a sphere at the corners) on a plane,
   a horizontal force below $\mu m g$: with `frictionStiffness` the displacement settles at $F/k_t$ and stays
   (no creep), without it the creep velocity $F v_\varepsilon/(\mu m g)$ - both checked.
4. **Slip limit**: the same load above $\mu m g$ slides with the Coulomb force.
5. **Sphere on a slope**: with rolling resistance the sphere stays at rest below the angle
   $\tan\alpha = \mu_\rho$ (with a rolling stick state exactly, without it creeping slowly), above it rolls.
6. **Sphere-sphere**: a sphere rolling on a large fixed sphere, the effective radius in the lever arm.
7. **Rolling disc**: the dry rolling resistance of the disc, deceleration as in 1 with the disc inertia; the existing
   rollingDiscRollingFrictionTest stays unchanged (the default 0).
8. **Defaults**: all existing contact test models unchanged (the parameters default to 0, the data node sizes stay).

## 6. Recommendation and sub-steps

Recommendation: rolling and drilling resistance as torques with a dry regularized part and a viscous part, and the
bristle stiffness as an optional state per contact point; all off by default; one shared law beside
`ContactPrimitiveForce`; the data node grows by the options. Sub-steps:

1. The law (`ContactPrimitiveTorque`) and ContactSphereTriangle with rolling and drilling resistance, data node
   with the regimes; tests 1, 2, 5 (without bristle).
2. ContactSphereSphere, SphereCylinder, SphereTorus; test 6.
3. The bristle stiffness of the sliding friction in the sphere contacts (#2097); tests 3, 4.
4. The point contacts of `ContactPrimitiveForce` (cylinder, cone, convex) where the contact point and the radius are
   defined; the line contacts with rolling about the axis.
5. The dry rolling resistance and drilling of ConnectorRollingDiscPenalty; test 7.
6. A stick state of rolling and drilling, if 3 shows the need; its stiffness from `frictionStiffness` and the radius,
   no parameters of its own (3.4).
7. The documentation: one general section on friction, rolling and drilling for the contact objects (with the
   parameter table of 3.5) instead of the same text per object.

## 7. Open questions

Decided by the maintainer 2026-11-16 (revision2026c step RG4.38): 1 proportional, 5 the proposed names; the others
follow the proposals until decided otherwise. Maintainer 2026-11-16: a rolling stiffness is the bristle stiffness of
the contact itself - so no `rollingStiffness`/`drillingStiffness` (3.4, 3.5); a comparison with the penalty-based
rigid body contact and DEM (section 8).

1. The viscous rolling and drilling terms proportional to the normal force (as the rolling disc) or constant
   dampings? Proposed: proportional.
2. The drilling radius as a parameter (proposed) or from the overlap of the Hertz contact?
3. The bristle state from the material points in body coordinates (exact, proposed for the spheres) or integrated
   from the velocity (simpler, works for all objects)?
4. Should the data node size depend on the options (proposed), or should every contact object get the full data
   block always (simpler, a fixed size, wasted memory and a change of size for existing models)?
5. The names: `rollingFriction`/`drillingFriction` (proposed, with `dynamicFriction` for sliding), or
   `rollingResistance`/`drillingResistance`?
6. Is the rolling disc's force form of `rollingViscousFriction` (a force at the trail point) kept, or changed to the
   torque form of 3.2 (equivalent for a disc on a plane up to the lever arm)?

## 8. Comparison with penalty-based rigid body contact and DEM

The contact objects of Exudyn are penalty contacts of rigid bodies, the same family as the soft-sphere discrete
element method (DEM) of Cundall and Strack: the bodies overlap, and the force is a function of the overlap, its
rate and the relative motion at the contact point. What differs is mainly the friction, the time integration and
the number of contacts.

### 8.1 Normal force

- **Linear spring-dashpot** (Cundall-Strack): $f_n = k_n \delta + d_n \dot\delta$. Exudyn's default:
  `contactStiffness`, `contactDamping` with `contactStiffnessExponent` $= 1$ (`ContactPrimitiveForce.h:42-49`).
- **Hertz**: $f_n = k_n \delta^{3/2}$, in Exudyn by `contactStiffnessExponent` $= 1.5$ with the same damping term
  (`ContactPrimitiveForce.h:44-46`); the DEM codes use the Hertz-Mindlin stiffness from the material ($E^*$,
  $R^*$), Exudyn the stiffness as a parameter.
- **Hunt-Crossley** and **Gonthier/Carvalho-Martins**: a damping proportional to $\delta^n \dot\delta$ from the
  coefficient of restitution and the impact velocity of the data node (`impactModel`,
  `ContactPrimitiveForce.h:67-95`); the linear dashpot of Cundall-Strack gives a constant restitution, but a
  tensile force at the end of the impact, which these models avoid.
- **Elasto-plastic with adhesion**: the Edinburgh-type loading/unloading law of ObjectContactSphereSphere (#3336,
  `ContactPrimitiveForce.h:51-66`), as in the cohesive DEM models (Luding 2008).

So the normal force is on the level of the common DEM contact models; nothing changes there for RG4.38.

### 8.2 Tangential force

| | DEM (Cundall-Strack, Mindlin-Deresiewicz) | Exudyn today | RG4.38 |
|---|---|---|---|
| model | spring $k_t$ on the accumulated tangential displacement, dashpot, cut at $\mu f_n$ | Coulomb, regularized: linear in $v_t$ below `frictionProportionalZone` (`ContactPrimitiveForce.h:111-117`) | the spring as an option: `frictionStiffness`, `frictionDamping` (3.4) |
| state | the tangential spring per contact, rotated with the contact plane | the regime of the last post-Newton step | the bristle $\uv_b$ per contact point |
| at rest under a load below $\mu f_n$ | exactly at rest, displacement $F/k_t$ | creeps with $F v_\varepsilon / (\mu f_n)$ | at rest |
| stiffness | a fraction of $k_n$, e.g. $k_t/k_n = 2(1-\nu)/(2-\nu)$ of Mindlin; the factor varies between the codes | none | a parameter |

The bristle of #2097 is the Cundall-Strack tangential spring; the regularized Coulomb law is what the multibody
penalty contacts use, which works with implicit solvers and large steps but creeps.

### 8.3 Rolling and drilling resistance

The DEM literature sorts the rolling resistance models into four kinds (Ai et al. 2011):

| type | model | in RG4.38 |
|---|---|---|
| A | constant directional torque $\mu_r r f_n$ against the rolling velocity | the dry part of 3.2, regularized below $\omega_\varepsilon$ - without it, type A oscillates at rest |
| B | viscous torque, proportional to the rolling velocity | the viscous part of 3.2 (`rollingViscousFriction`), proportional to $f_n$ |
| C | elastic-plastic spring-dashpot (EPSD): a rolling spring $k_r$ on the relative rotation, a dashpot, cut at $\mu_r r f_n$ (Iwashita and Oda 1998) | the optional stick state of sub-step 6 |
| D | a torque independent of the contact, e.g. on the particle angular velocity | not proposed |

- Type C is the rotational version of the tangential spring. Its stiffness $k_r$ is not independent: the authors
  derive it from $k_t$ or $k_n$ and the contact or rolling radius, $k_r \sim k_t r^2$ or $k_r \sim k_n (\mu_r r)^2$;
  the factor varies between the authors (Ai et al. 2011, Wensrich and Katterfeld 2012). This is why no
  `rollingStiffness` is proposed (3.4): it would be a second parameter for the same stiffness of the contact patch.
- Type C is the only kind that keeps a sphere at rest on a slope and dissipates no energy then; type A without
  regularization chatters, with regularization it creeps slowly (as the sliding friction).
- **Drilling (twisting)**: DEM uses the same kinds about the normal, mostly the type A or C torque with the radius
  of the contact patch; the dry torque $\tfrac{2}{3}\mu a f_n$ of a uniform pressure is the usual estimate (3.3).

### 8.4 Time step and solvers

- Explicit DEM needs $\Delta t \lesssim 0.1 \ldots 0.2 \sqrt{m/k_n}$, per contact, and the rotational springs of
  type C add a limit $\sqrt{I/k_r}$, which for a small sphere ($I \sim m r^2$, $k_r \sim k_t r^2$) is of the same
  order but grows worse with a large $k_r$; Exudyn's explicit solvers have the same limits.
- The implicit solvers of Exudyn are not limited by the stiffness but by the switching of the regimes, which the
  post-Newton step handles (section 4); the regularized laws are smooth, so the step is limited by
  $\omega_\varepsilon$ and $v_\varepsilon$ instead.
- The bristle and type C states must be updated once per step, in the post-Newton step or the post-step of the
  explicit solver; in the Newton iteration they stay fixed, as in the DEM codes, where they are updated once per
  step anyway.

### 8.5 What is not taken over

- The material-based stiffness (Hertz-Mindlin from $E$, $\nu$): Exudyn keeps the stiffness as a parameter; a
  helper computing it from the material could come with the documentation (sub-step 7).
- Contact-independent damping of type D: a body damping, not a contact model.
- The many-particle side (neighbour search, sleeping, GPU): docs/dev/design/futureContactModule.md.

### 8.6 Literature

- P. A. Cundall, O. D. L. Strack, A discrete numerical model for granular assemblies, Géotechnique 29 (1979).
- R. D. Mindlin, H. Deresiewicz, Elastic spheres in contact under varying oblique forces, J. Appl. Mech. 20 (1953).
- K. H. Hunt, F. R. E. Crossley, Coefficient of restitution interpreted as damping in vibroimpact, J. Appl. Mech. 42
  (1975).
- K. Iwashita, M. Oda, Rolling resistance at contacts in simulation of shear band development by DEM, J. Eng. Mech.
  124 (1998).
- S. Luding, Cohesive, frictional powders: contact models for tension, Granular Matter 10 (2008).
- J. Ai, J.-F. Chen, J. M. Rotter, J. Y. Ooi, Assessment of rolling resistance models in discrete element
  simulations, Powder Technology 206 (2011).
- C. M. Wensrich, A. Katterfeld, Rolling friction as a technique for modelling particle shape in DEM, Powder
  Technology 217 (2012).
