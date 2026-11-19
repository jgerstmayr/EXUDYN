# Rolling, drilling and bristle friction of the contact objects

How five contact items compute the rolling and drilling resistance (#2131) and the elastic tangential stiffness of the
sliding friction, the bristle (#2097), where the code is shared, what the data node holds and why. What a user sets is
{ref}`sec-contact-friction`; the contact points, the normal force and the active set are in
[contactPrimitives.md](contactPrimitives.md).

## 1. Which items have what

| item | rolling resistance | rolling radius $r_\rho$ | drilling resistance | bristle | code |
|---|---|---|---|---|---|
| ObjectContactSphereTriangle | the part of $\boldsymbol{\omega}_r$ normal to $\mathbf{n}$ | $r_S$ | yes | yes, 1 point | `CObjectContactSphereTriangle.cpp` |
| ObjectContactSphereTorus | as SphereTriangle | $r_S$ | yes | yes, 1 point | `CObjectContactSphereTorus.cpp` |
| ObjectContactCylinderTriangle | about the axis of cylinder 0 | $r$ | no | yes, per point | `ContactPrimitivePoints.h` |
| ObjectContactCylinderCylinder | about the axes of both cylinders | $r_0 r_1/(r_0 + r_1)$; hollow $r_0 r_1/(r_1 - r_0)$ | no | yes, per point | `ContactPrimitivePoints.h` |
| ObjectContactConvexConvex | no | - | no | yes, per point | `ContactPrimitivePoints.h` |

The parameters, all 0 by default, so that a model without them is unchanged: `rollingFriction` $\mu_\rho$ (1),
`rollingViscousFriction` $\mu_{\rho v}$ (s/m), `drillingFriction` $\mu_{dr}$ (1), `drillingRadius` $a$ (m),
`drillingViscousFriction` $\mu_{dv}$ (s/m), `frictionStiffness` $k_t$ (N/m), `frictionDamping` $d_t$ (N s/m). The
names follow `dynamicFriction` of the sliding friction, `rollingViscousFriction` of ObjectConnectorRollingDiscPenalty
and `frictionStiffness` of ObjectContactFrictionCircleCable2D. `frictionProportionalZone` $v_{reg}$ is the one
regularization of sliding, rolling and drilling.

The other contacts - SphereSphere, SphereCylinder, ConeCone, ConeTriangle, PrimitiveConvex, ConnectorRollingDiscPenalty
(which keeps its viscous `rollingViscousFriction`), ConvexRoll, the 2D contacts - have none of them, and GeneralContact
neither: the features are where a model needs them and stay simple. Rolling and pivoting friction of the spheres and
triangles of GeneralContact is #833, a matter of the contact module (`docs/dev/design/futureContactModule.md`).

ConvexConvex has no rolling resistance: its contact points on a face resist rolling by their lever arms. It has the
bristle, because the regularized friction lets a polytope under a tangential load below the Coulomb limit slide
(#3549).

## 2. Kinematics at a contact point

With the contact normal $\mathbf{n}$ from body 0 to body 1 and the global angular velocities of the markers, the
relative angular velocity $\boldsymbol{\omega}_r = \boldsymbol{\omega}_1 - \boldsymbol{\omega}_0$ is split into

- drilling: $\omega_d = \mathbf{n}^T\boldsymbol{\omega}_r$,
- rolling, for a sphere: $\boldsymbol{\omega}_\rho = \boldsymbol{\omega}_r - \omega_d\,\mathbf{n}$;
- rolling, CylinderTriangle: $\boldsymbol{\omega}_\rho = (\mathbf{a}^T\boldsymbol{\omega}_r)\,(\mathbf{a} -
  (\mathbf{a}^T\mathbf{n})\,\mathbf{n})$ with the axis $\mathbf{a}$ of the cylinder, the local $z$ axis of marker 0; it
  vanishes for a cylinder standing on its cap, so that a spinning standing cylinder has no resistance;
- rolling, CylinderCylinder: with the parts $\mathbf{e}_i = \mathbf{a}_i - (\mathbf{a}_i^T\mathbf{n})\mathbf{n}$ of
  the two axes normal to $\mathbf{n}$ and $c = (\mathbf{e}_0^T\mathbf{e}_1)^2/(|\mathbf{e}_0|^2|\mathbf{e}_1|^2)$,
  $\boldsymbol{\omega}_\rho = \left((\mathbf{e}_0^T\boldsymbol{\omega}_r)\mathbf{e}_0 +
  (\mathbf{e}_1^T\boldsymbol{\omega}_r)\mathbf{e}_1\right)/(1 + c)$: the rotation about the common axis of parallel
  cylinders, the whole rolling part of crossed ones.

The sliding velocity $\mathbf{v}_t$ at the contact point is unchanged; rolling without sliding gives $\mathbf{v}_t =
0$ and $\boldsymbol{\omega}_\rho \neq 0$. For the sphere contacts $\mathbf{n}$ and the normal force $f_n$ are those of
the one point; SphereTorus takes the normal from the center of the groove circle to the sphere center, and the
curvature of the groove does not enter the lever arm. For the items of several points, `RollingTorque` takes the sum
of the normal force vectors of the points: its length is $f_n$, its direction $\mathbf{n}$.

## 3. The rolling and drilling torque

`ContactResistanceFactor(mu, muViscous, radius, omegaNorm, vZone)` in `src/ImplObjects/ContactPrimitiveForce.h` is the
factor per normal force and angular velocity,

$$
c(\mu, \mu_v, r, |\omega|) = \frac{\mu\, r}{\max(|\omega|,\ v_{reg}/r)} + \mu_v\, r^2 ,
$$

and the torque on marker 0, its negative on marker 1, is

$$
\boldsymbol{\tau} = c(\mu_\rho, \mu_{\rho v}, r_\rho, |\boldsymbol{\omega}_\rho|)\, f_n\, \boldsymbol{\omega}_\rho +
c(\mu_{dr}, \mu_{dv}, a, |\omega_d|)\, f_n\, \omega_d\, \mathbf{n} .
$$

`ContactPrimitiveTorque` evaluates both parts for the sphere contacts; `ContactPoints::RollingTorque` the rolling part
for the cylinder contacts, with the same factor function.

- **The dry part** is a torque of size $\mu_\rho r_\rho f_n$ against the rolling velocity - the lever arm $\mu_\rho
  r_\rho$ is the coefficient of rolling resistance (a length) of the literature - and linear below the angular
  velocity $v_{reg}/r_\rho$; the zone is the sliding zone seen at the radius, so no parameter is added.
- **The viscous part** is proportional to the normal force, $\mu_{\rho v} r_\rho^2 f_n$, as the force $\mu_{rv}|f_n|
  \mathbf{v}_{trail}$ of the rolling disc: it vanishes without contact and scales with the load.
- **The drilling radius** is a parameter, the effective radius of the contact patch; for a uniform pressure on a disc
  of radius $a_p$ the dry torque is $\frac{2}{3}\mu a_p f_n$, a guide to choose it. Taking $a$ from the overlap of the
  Hertz contact, $a = \sqrt{r_\rho\delta}$, would add no parameter but is tiny for a stiff penalty contact and zero at
  first contact.
- **No data coordinates**: the torque is continuous in the angular velocities, so its regime follows from the current
  ones, without an active set. An active set in the data node, as the sliding friction has it, failed at the start:
  with the data initialized to 0, the first step of a sphere rolling with 10 rad/s took the regularized torque (49
  instead of 0.049 N m), which threw the sphere into sliding, and the discontinuous iteration accepted the slip regime;
  the rolling deceleration came out 1.5 times too large, the drilling one 1.12 times (#3560).
- **No stick state** of rolling or drilling (#3590): below the limit torque the resistance is proportional to the
  angular velocity, so a sphere on a slope flatter than $\arctan\mu_\rho$ creeps slowly, and a rolling wheel is slowed
  down but does not stop completely by the rolling resistance alone. The resistance models the dissipation of rolling,
  not a holding torque. A rolling stiffness would not be a property of its own either: it is the bristle of the contact
  patch seen at the lever arm, $k_\rho \sim k_t r_\rho^2$, $k_d \sim k_t a^2$, so there are no parameters
  `rollingStiffness` and `drillingStiffness`.
- Marker 0 must give the orientation where rolling or drilling is set: the requested marker type of the item is
  generated from the declared conditions, which may name several parameters for one type. For the triangle or plane,
  marker 1, the angular velocity of its body enters $\boldsymbol{\omega}_r$.
- The output Torque of the items includes $\boldsymbol{\tau}$; `contact.showContactForces` draws the forces only.

## 4. The bristle

With $k_t \neq 0$ the bristle replaces the regularized friction of a point: `ContactPrimitiveForce` is called with the
friction coefficient 0, and the bristle force is added. `BristleForce` (in `ContactPrimitivePoints.h` for all items but
SphereTriangle, which has its own copy of the same code in its .cpp):

1. $\mathbf{u}_{b,0}$, the bristle of the start of the step from the data node, projected onto the current tangent
   plane, $\mathbf{u}_{b,0} - (\mathbf{u}_{b,0}^T\mathbf{n})\mathbf{n}$;
2. the trial $\mathbf{u}_{trial} = \mathbf{u}_{b,0} + \Delta t\, \mathbf{v}_t$ with the step size $\Delta t$ of the
   current step and the force $\mathbf{f}_{trial} = k_t\mathbf{u}_{trial} + d_t\mathbf{v}_t$;
3. stick, $|\mathbf{f}_{trial}| \le \mu f_n$: the friction force $\mathbf{f}_{trial}$, $\mathbf{u}_b =
   \mathbf{u}_{trial}$; slip: the force $\mu f_n\, \mathbf{f}_{trial}/|\mathbf{f}_{trial}|$ and $\mathbf{u}_b$ that
   force divided by $k_t$ - the return mapping to the Coulomb limit; in slip by the data with the trial force below the
   limit, the trial force (continuous at the limit, no direction of a vanishing force).

$f_n = \max(0, -\mathbf{f}\cdot\mathbf{n})$ of the normal law, with its damping. The limit holds for the bristle force
with its damping, $k_t\mathbf{u} + d_t\mathbf{v}_t$: a limit on $k_t|\mathbf{u}|$ alone let the damping exceed it, and
a cylinder pushed above the limit chattered between stick and slip with up to 60 % more friction (#3572).

The bristle is integrated from the velocity, not taken from material points stored in body coordinates: the
integration works for every item without a material point, and the stick of a body under a constant load is exact up
to the projection onto the tangent plane. $\mathbf{u}_b$ is reset to zero when its point is not in contact.
`frictionStiffness` needs `dynamicFriction`, the limit; with $k_t = 0$ the regularized friction is as before.

## 5. The data node

| item | without the bristle | with the bristle |
|---|---|---|
| SphereTriangle, SphereTorus | 4: gap, tangential velocity, impact velocity, plastic overlap (0 if unused) | 8: data 4..6 $\mathbf{u}_b$ (global), 7 the slip flag |
| CylinderTriangle, CylinderCylinder (4 blocks) | 12, 16 with `contactPlasticityRatio` | 28, 32 |
| CylinderCylinder with `isHollowCylinder1` (8 blocks) | 24, 32 | 56, 64 |
| ConvexConvex (8 blocks) | 24, 32 | 56, 64 |

In the items of several points a block is the gap, the tangential velocity, the impact velocity, the plastic overlap if
used (`BristleIndex` 3 or 4), and with the bristle $\mathbf{u}_b$ and the slip flag (`BlockSize` 3, 4, 7 or 8).
`GetDataVariablesSize` gives the size by the options, checked at Assemble against the NodeGenericData; the Create
functions size it (SphereTorus has no Create function). A fixed full block for every item would have changed the data
size of existing models. The shared code detects at compile time whether the parameters of an item have
`frictionStiffness` or `rollingFriction` (`HasBristle`, `HasRolling`), so the items without them are unchanged.

- **A bristle belongs to the number of its point.** A change of the points - a cylinder tipping onto its cap - starts
  the bristles anew. ConvexConvex gives its candidates to the blocks by their point ids when the bristle is on, so
  that a point keeps its bristle; without it they go deepest first (#3349), so that the points in contact take the first
  blocks when there are more than 8 candidates.

## 6. Post Newton step, Jacobian, solvers

- **Post Newton**: with the bristle, `BristleForce` with the regime from the current state; if it differs from the slip
  flag of the data, the error $|k_t|\mathbf{u}_{trial}| - \mu f_n|$ is added and the discontinuous iteration repeats
  the step; $\mathbf{u}_b$ after the return mapping and the flag are written. During Newton the regime comes from the
  data, so it does not switch inside an iteration. The switch error of the regularized friction is skipped with the
  bristle. Rolling and drilling add nothing to the post Newton step.
- **Jacobian**: the items have `jacobian='numerical'` with `velocityDerivative=True` (#2745): the torque depends on the
  angular velocities, and the local numerical Jacobian of the connector covers it without code of its own. The
  regularized dry part is stiff in $\omega$ below $v_{reg}/r_\rho$, as the sliding friction in $\mathbf{v}_t$. After a
  switch of a state the modified Newton method takes a new Jacobian (`discontinuous.updateJacobianAfterSwitch`, #3574).
- **Solvers**: the bristle is written in the post Newton step, so it needs an implicit or the static solver; the
  explicit solvers do no post Newton step. Rolling and drilling, without a state, work with all solvers.
- **Refused at Assemble**: drilling without `drillingRadius`, `frictionStiffness` without `dynamicFriction`, the new
  parameters together with `contactForceUserFunction` (the user function replaces the whole law), a data node of the
  wrong size.

## 7. Relation to penalty contact and DEM

The contacts are penalty contacts of rigid bodies, the family of the soft-sphere discrete element method of Cundall and
Strack (1979). The bristle is their tangential spring on the accumulated tangential displacement, cut at $\mu f_n$;
the regularized Coulomb law of the multibody penalty contacts works with implicit solvers and large steps but lets a
body creep with $F v_{reg}/(\mu f_n)$ under a load $F$ below the limit, which the bristle removes. In the classification
of rolling resistance models of Ai et al. (2011), the dry part is type A (a constant torque against the rolling
velocity), regularized because type A without it chatters at rest, and the viscous part type B; type C, a rolling
spring cut at the limit torque, is the stick state not built (section 3), and its stiffness is derived from $k_t$ or
$k_n$ and a radius by every author, with factors that differ between them. Drilling uses the same kinds about the
normal with the radius of the patch.

- P. A. Cundall, O. D. L. Strack, A discrete numerical model for granular assemblies, Geotechnique 29 (1979).
- J. Ai, J.-F. Chen, J. M. Rotter, J. Y. Ooi, Assessment of rolling resistance models in discrete element simulations,
  Powder Technology 206 (2011).

## 8. Tests

| test model | what, measured |
|---|---|
| `contactSphereTriangleRollingTest.py` | a sphere on the infinite plane, generalized-alpha, 1 ms: dry rolling from 1 m/s, 0.649634 m/s after 1 s against $v_0 - \frac{5}{7}\mu_\rho g t$ = 0.649643; viscous 0.030138 against 0.030090; drilling from 10 rad/s, 5.09505 against 5.095 after 0.4 s, the output Torque; a block on four spheres under $0.4\mu m g$: with the bristle at rest at 4.917e-5 against $F/(4k_t)$ = 4.905e-5 (the block tilts a little), velocity 3e-16, without it the creep $F v_{reg}/(\mu m g)$ to 1e-12; under $1.5\mu m g$ slip, 2.4491 against 2.4525 m/s; the data sizes |
| `contactCylinderTriangleRollingTest.py` | dry rolling 0.6730 m/s after 1 s against 0.673 ($\frac{2}{3}\mu_\rho g$), viscous 0.03807 against 0.03801; the standing cylinder keeps its 10 rad/s; stick at $F/(2k_t)$ within 1 %, slip 2.440 against 2.4525 m/s; the data sizes, a wrong one refused |
| `contactCylinderCylinderRollingTest.py` | a cylinder ($r = 0.1$) spinning in place on a fixed one ($R = 0.3$) on a GenericJoint, no sliding friction: 6.32130 against 6.32125 rad/s after 0.5 s (dry), 0.633513 against 0.633511 (viscous), inside the hollow cylinder 2.64260 against 2.64250; stick at $F/(2k_t)$ and slip of the cylinder; ConvexConvex: a cube on a box at $F/(4k_t)$, creep without the bristle, slip, at rest without load from a data node apart (#3573); the data sizes |
| `contactSphereTorusRollingTest.py` | a sphere pressed outwards into the groove in the plane of the torus, spinning in place without sliding friction: dry and viscous rolling, drilling; a disc on three preloaded spheres: stick at 0.4 of the limit (1.81974e-4 against 1.81984e-4), creep without the bristle, slip at 1.5 times the limit (0.3 %); data sizes and refusals |
