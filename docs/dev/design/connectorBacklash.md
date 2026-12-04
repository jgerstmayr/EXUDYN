# Backlash in ObjectConnectorCoordinateSpringDamperExt, and the joint axes

A design note, 2026-12-03, decided by the maintainer on 2026-12-04 and implemented as #3872 (backlash), #3873 (stops
that never pull), #3874 (PostNewton user function), #3875 (the friction texts) and #3876 (the contact law). Section 1
is the model as built, 2 the check of the data coordinates that decided the variant, 3 the stops, 4 the user function,
5 the contact law, 6 the alternatives still worth knowing, 7 the tests, 8 the joint axes (`JointAxisFeatures`, #3877).

## 1. The model (variant V2)

The connector acts on $q = f_1 q_{m1} - f_0 q_{m0}$, $v = f_1 v_{m1} - f_0 v_{m0}$ with

$$f = k\,(q - x_{off}) + d\,(v - v_{off}) + f_{friction} + f_{limits} + f_{backlash}.$$

Three parameters: `backlash` $b$ (width of the play, 0 = none), `backlashStiffness` $k_b$, `backlashDamping` $d_b$.
The play lies about the offset, the flanks at $e = q - x_{off} = \pm b/2$:

$$f_{backlash} = \begin{cases} \max\big(0,\; k_b (e - b/2) + d_b (v - v_{off})\big) & d_{bl} > 0 \\
\min\big(0,\; k_b (e + b/2) + d_b (v - v_{off})\big) & d_{bl} < 0 \\ 0 & d_{bl} = 0 \end{cases}$$

- `stiffness` and `damping` act everywhere: inside the play they are the remaining stiffness and damping (a softening;
  0 for a free play); $k_b$, $d_b$ are added at the flanks, exactly as `limitStopsStiffness`/`Damping` at the stops, so
  the mesh stiffness is $k + k_b$.
- The play moves with the offset: a massless drive (connector between ground and load, `offset` the set value,
  `velocityOffset` its rate) has its play between motor and load; the flank damping and the step to the flank use
  $v - v_{off}$, the speed relative to the flanks.
- Gear stage between two shafts: `factor0` $= 1/n$, `factor1` $= 1$, so $q$ and $b$ are load angles; a circumferential
  backlash $j_t$ on the pitch circle $r_1$ of the load gear gives $b = j_t / r_1$ (`exudyn.machines.InvoluteGear` has
  $j_t$ as `backlash`); an external mesh has `factor0` $= -1/n$.
- Limit stops (absolute values of $q$) and play coexist in one connector.
- The data node has 3 data coordinates, 4 with backlash; the 4th is the flank state $d_{bl}$ (signed penetration, 0
  inside the play). The switching shares the code of the limit stops (`ComputeStops`, `RecommendStepToSwitch` in
  CObjectConnectorCoordinateSpringDamperExt.cpp): the state is frozen during the Newton iterations, the PostNewton step
  switches it with the force error of the switch and recommends the step to the switch; the Jacobian is the local
  numerical one with the frozen state, as before.
- With $k = 0$ and no mass on one side of the play the system is singular inside the play; documented.

Implementation: definitions/itemDefsObjects.py (parameters, description with a section *Backlash*, the user
function), src/ImplObjects/CObjectConnectorCoordinateSpringDamperExt.cpp, the consistency check in
src/System/checkPreAssembleConsistenciesObjects.cpp, the call of the user function in
src/System/evaluateUserFunctions.cpp; example python/Examples/gearBacklash.py.

## 2. The number of data coordinates (step 1, decisive)

Checked before the implementation: does anything depend on a fixed count of 3 data coordinates of this item?

| place | finding |
|---|---|
| `GetDataVariablesSize` | used only in consistency messages of other items, not for the LTG lists (those take the node's `GetNumberOfDataCoordinates`); now `backlash != 0 ? 4 : 3` |
| consistency check | did not check the count at all (a smaller node failed only at the index access); now: 3, or 4 with backlash; more only with a postNewtonStepUserFunction; with both user functions any count |
| springForceUserFunction, Python and symbolic | gets only scalars, no data coordinates - unaffected |
| symbolic user functions in general (Symbolic.cpp, PySymbolicUserFunctionSet.h) | the generator writes a variadic wrapper per signature; a vector argument of run-time size is recorded through its components, so a data vector of 3 or 4 is fine; a recording reads `mbs.GetNodeOutput` and `mbs.systemData.GetTime` live (`_ItemOutput`, `_ContextValue`) |
| symbolic user items of RG12 | no use of this item |
| Python library | `Robot._AddJointConnectors` (roboticsCore.py) creates the end-stop connector with a node of 3, no backlash - unchanged; the other `numberOfDataCoordinates=3` sites belong to `ObjectConnectorRollingDiscPenalty` |
| output variables, sensors | Displacement, Velocity, Force - no data; a SensorNode on the data node has the node's size |
| solution file, assembly, explicit solvers | sized by the nodes; the PostNewton switching of the explicit solvers is generic |
| MiniExamples, tests | nodes of 3 without backlash - unchanged |
| run-time change of `backlash` | the check runs at Assemble, `HasDiscontinuousIteration` is evaluated there too; a backlash set later on a node of 3 is caught by a check in the force computation |

Result: no real problem; the count depending on the backlash is safe, V2 was implemented as decided.

## 3. Stops that push and never pull

The contact part of a stop or flank (its stiffness and damping) is clamped to the side of the stop -
$\max(0,\cdot)$ at the upper, $\min(0,\cdot)$ at the lower - as the contacts do, for the existing limit stops too,
without a parameter (#3873). A damped stop now releases when its force is zero, before the penetration is zero
(coordinateSpringDamperExtStopsNoPullTest.py: the rebound velocity of the Kelvin-Voigt contact released at zero force,
0.25 % with steps of $10^{-4}$; a pulling damper gives 12 % less). The clamp is a kink inside the frozen state, handled
by the numerical Jacobian.

On the way, the PostNewton step no longer switches the regularized friction (`frictionProportionalZone` $\neq 0$, no
state) when the item has limit stops; the friction CASE 2 reads `frictionProportionalZone == 0`, its sticking
spring-damper is $k_\mu$, $d_\mu$, `dynamicFrictionForce` is the dry friction, the messages name the right parameter
(#3875).

Changed reference values: coordinateSpringDamperExt.py (a mass at 10 m/s between stops with damping 10: the damper
pulled at each opening), coordinateSpringDamperExtLimitStopStepTest.py (no damping: only the iterations in the frozen
contact state, $2.5\cdot 10^{-6}$), robotFrictionEndStopsTest.py (the end stops of the robots).

## 4. The PostNewton user function

`postNewtonStepUserFunction(mbs, t, itemNumber, displacement, velocity, offset, velocityOffset, dataCoordinates,
dataCoordinatesStartOfStep)` returns $[\varepsilon_{PN}, \Delta t_{recom}, d^k]$ ($2 + n_d$ values), the convention of
`ObjectConnectorUser` and `ObjectGenericDAE`; a wrong size is refused with a message. It replaces the built-in switching
(friction, stops, backlash), as `springForceUserFunction` replaces the built-in law; the force of a custom state comes
from the springForceUserFunction, which reads the state by `mbs.GetNodeOutput(nodeNumber, Coordinates)`. Symbolic
support came from the generator without new machinery (the signature test counts it, symbolic = Python);
coordinateSpringDamperExtPostNewtonUserFunctionTest.py reproduces the built-in limit stops bit for bit in Python and
as recording. The data node of the two user functions may have any number of coordinates.

## 5. The contact law of stops and flanks

Implemented as #3876. `impactModel` (`ContactImpactModel`: `Linear` 0, the default; `HuntCrossley` 1;
`GonthierCarvalhoMartins` 2), `restitutionCoefficient` $e$ and `minimumImpactVelocity` - the names, numbering and
formulas of `ObjectContactCoordinate` and the sphere and primitive contacts; one law for the limit stops and the
flanks. (The maintainer's word `contactModel` is taken by `ObjectContactCurveCircles` for the integral or point
model; the law of the impact is `impactModel` in every contact item.) With the depth $\delta$, its rate
$\dot\delta$ and the stiffness and damping $k_s$, $d_s$ of the stop:

$$f_s = \max\big(0,\; k_s\delta + d_s\dot\delta - \lambda\,\delta\,\dot\delta\big), \qquad \lambda = \frac{k_s}{v_-}\,c(e),$$

$c(e)$ the factor of the model (0 for Linear). The factor $\lambda$ is computed in one place,
`ContactImpactDampingFactor` in src/ImplObjects/ContactPrimitiveForce.h, which `ContactPrimitiveForce`,
`ObjectContactCoordinate`, `ObjectContactSphereSphere`, `ObjectContactSphereTorus` and this connector call (the four
copies of the formula were merged, bit for bit). The stiffness $k$ of the connector is not part of the law.

**The impact velocity** $v_-$ is a data coordinate per stop set: 4 for the limit stops, 5 for the flanks, so a node of
6 coordinates whenever an impact model is set together with stops or backlash (3 and 4 otherwise, unchanged). The
start-of-step state was not an option: a contact lasts many steps and the velocity at its beginning is gone after the
first. The PostNewton step writes $|v|$ (at a flank $|v - v_{off}|$) when the frozen state of the iteration is free and
the new one is in contact - the iteration whose state was free computed the step without the stop, so $v$ is the
speed of the approach, and with `useRecommendedStepSize` the step ends at the contact; the later iterations of the
step and the later steps keep it until the next contact. A contact present from the start has $v_- = 0$ and the
linear law, unless `minimumImpactVelocity` $> 0$. This follows the rules of section 2: the count depends only on the
parameters (`GetDataVariablesSize`), the consistency check names it, and the force computation checks it for a later
change of the parameters.

Measured (coordinateSpringDamperExtImpactModelTest.py, 1 kg at 1 m/s on a stop of $10^5$ N/m, $d_s = 0$, steps of
$10^{-4}$ with the recommended step): rebound ratio over $e$ - Gonthier/Carvalho-Martins $e = 0.8$: $8\cdot 10^{-5}$,
$e = 0.5$: $5\cdot 10^{-4}$ (stop, flank, and a flank moving with the offset at 0.2 m/s), $e = 0.2$: 2.3 % (the
Gonthier branch below $e = 1/3$ is approximate); Hunt-Crossley $e = 0.95$: 0.25 %. The stops never pull with any law.

## 6. Alternatives (not taken, for reference)

- V1, `limitStopsRelativeToOffset` on the existing stops: one flag, but joint limits and play not in one item.
- A `springForceUserFunction` with a regularized dead zone: no state and no step recommendation; still the way for
  explicit solvers that should not switch.
- Two `ObjectContactCoordinate` (one per flank): impact models, but no gear ratio and no moving centre.
- A dedicated `ObjectConnectorGear` (mesh friction, efficiency, varying mesh stiffness): only if mesh friction is
  requested.
- Switching parameters in a PreStepUserFunction: one step late, no error control - discouraged.
- Measured remark: sensors written within a step (the multiples of the write period, #3286) interpolate the
  coordinates but take the data coordinates of the end of the step, so a sensor of the connector force sampled inside
  a step that switched a flank shows the force of the new state; the tests sample at the ends of the steps.

## 7. Tests (python/TestModels)

| test | what |
|---|---|
| coordinateSpringDamperExtBacklashTest.py | the force law swept across the play for $k = 0$ and $k > 0$ (exact); the play about a ramped offset, a load at rest on the flank, $e = -(\tau + k_b b/2)/(k + k_b)$; limits and play in one connector (round-off) |
| coordinateSpringDamperExtBacklashOscillationTest.py | free play, $T = 2b/v_0 + 2\pi\sqrt{m/k_b}$: $2\cdot 10^{-4}$ with, $2\cdot 10^{-3}$ without the recommended step |
| coordinateSpringDamperExtBacklashGearTest.py | gear stage $n = 4$ with a stick-slip load: hysteresis $b + 2 f_d/k_b$ ($4\cdot 10^{-7}$), lost motion of the motor (within one step) |
| coordinateSpringDamperExtStopsNoPullTest.py | the no-pull of a stop and a flank |
| coordinateSpringDamperExtPostNewtonUserFunctionTest.py | custom stops by the two user functions, Python and symbolic, equal to the built-in ones |
| coordinateSpringDamperExtImpactModelTest.py | the impact models at a stop and a flank (also a moving one): the rebound ratio is the restitution coefficient |

## 8. The joint axes: JointAxisFeatures

Moved here from itemHandles.md (its section 4, 2026-12-03); decided on 2026-12-04 and implemented as #3877: a class
`JointAxisFeatures` in `exudyn.utilities` (defined in rigidBodyUtilities.py, no `exudyn.joints` module), the argument
`axisFeatures` of `CreateRevoluteJoint`, `CreatePrismaticJoint` and `CreateGenericJoint`; stiffness and damping as two
parameters; limits, friction, servo and backlash with unique argument names and no sub-structures.

### 8.1 The ensemble

The ideal joints (`ObjectJointRevoluteZ`, `ObjectJointPrismaticX`, `ObjectJointGeneric`) stay as they are:
constraints without drives or friction. With `axisFeatures`, the Create function adds for the free coordinate:

| item | name | when |
|---|---|---|
| `MarkerBodiesRelativeRotationCoordinate` (revolute, a free rotation of the generic joint), with a `NodeGenericData` of 1 coordinate continuing the angle; `MarkerBodiesRelativeTranslationCoordinate` (prismatic, a free translation) | `AxisCoordinate:<joint>`, `AxisCoordinateData:<joint>` | always |
| `NodePointGround` and `MarkerNodeCoordinate`, one per system | `JointAxisGround`, `JointAxisGroundCoordinate` | the first time |
| `ObjectConnectorCoordinateSpringDamperExt` (marker 0 the ground, marker 1 the axis), with its data node of 3, 4 or 6 coordinates if limits, backlash or the bristle friction need one | `AxisConnector:<joint>`, `AxisConnectorData:<joint>` | a spring-damper, limits, backlash or friction |
| `ObjectConnectorCoordinate` with `offsetUserFunction`(`_t`) | `AxisServo:<joint>` | `servoOffsetUserFunction` |

`<joint>` is the joint's name, the automatic one (`object5`) if none is given; the generic joint puts the axis index
before the colon (`AxisConnector5:<joint>`). The items are found by `mbs.GetObjectNumber`, `GetMarkerNumber`,
`GetNodeNumber`; the Create function returns the joint index, as before (the handles of itemHandles.md, RG9.26.2, will
carry them as `createInfo`). The joint frame enters the coordinate marker as `localRotation0/1` (rotation, `axis0` the
axis of the joint frame) or as `axis0` in body 0 (translation), so the coordinate is 0 in the reference configuration.
One connector carries spring, damper, limits, backlash, friction and the impact model (#3876).

### 8.2 The fields

```python
from exudyn.utilities import JointAxisFeatures

axis = JointAxisFeatures(stiffness=1e3, damping=20.,                     #a PD servo, its set value in offset
                         limitsLower=-0.5*pi, limitsUpper=0.5*pi, limitsStiffness=1e5, limitsDamping=1e2,
                         backlash=0.01, backlashStiffness=1e4, backlashDamping=10,
                         impactModel=exu.ContactImpactModel.GonthierCarvalhoMartins, restitutionCoefficient=0.5,
                         staticFriction=2., dynamicFriction=1.5, viscousFriction=0.1, stickingStiffness=1e4)
oJoint = mbs.CreateRevoluteJoint(name='hinge', itemNumbers=[b0, b1], position=p, axis=[0,0,1], axisFeatures=axis)
oConnector = oJoint.createInfo.axisConnectorNumber           #or mbs.GetObjectNumber('AxisConnector:hinge'); set its offset in a PreStepUserFunction
```

The shorter names of the joint, each documented in the docstring with the item parameter it sets:
`stiffness`, `damping`, `offset`, `velocityOffset` (the same); `limitsLower`/`Upper`/`Stiffness`/`Damping`
(`limitStops...`, `useLimitStops` when the limits are given); `backlash...`, `impactModel`, `restitutionCoefficient`,
`minimumImpactVelocity`, `stickingStiffness`, `stickingDamping`, `exponentialDecayStatic`, `frictionProportionalZone`
(the same); `dynamicFriction` (`dynamicFrictionForce`), `staticFriction` (`staticFrictionOffsetForce`, the offset above
the dynamic friction at rest), `viscousFriction` (`viscousFrictionFactor`); `servoOffsetUserFunction`(`_t`) (the
`offsetUserFunction`(`_t`) of the servo constraint). `JointAxisFeatures.ConnectorParameters()` is the one place of the
mapping. The class is a plain class with a validating constructor (as `TreeLink`), not a dataclass: the utility
documentation is generated from the `__init__` arguments; `Check(where)` runs again in the Create function, so a field
changed after the construction is checked too. The checks are those of the items: Real, UReal, PReal, the restitution
coefficient in $(0, 1]$, `impactModel` an `exu.ContactImpactModel` or 0, 1, 2, lower $\le$ upper, the user
functions callable.

The servo: `servoOffsetUserFunction` alone selects the constraint; a PD servo is `stiffness`/`damping` with the set
value in `offset` (and `velocityOffset`), set by the user, e.g. in a PreStepUserFunction - the example of the
docstring. A limit on one side only leaves the other `None`, which the connector gets as `exudyn.cMath.maxFloat`
(`-maxFloat` below), the largest number of Exudyn's `Real`.

### 8.3 The checks of the Create function

All before the first item is added; a refused joint adds nothing:

- `axisFeatures` a `JointAxisFeatures` (revolute, prismatic) or a dict `{axis: JointAxisFeatures}` (generic, axis 0-5);
- the items two rigid bodies or ground objects (`ObjectIndex` of `RigidBody` or `Ground`): the relative coordinate
  markers need bodies, not node markers or FFRF bodies (an intermediate rigid body), and the joint's markers given in
  `itemNumbers` are refused;
- generic: the axis free (`constrainedAxes[axis] = 0`), and a rotation axis only with one or two free rotation axes:
  with two (a universal joint) the first free axis turns with body 0 and the second with body 1, as the joint
  constrains them perpendicular, so each angle is measured in its own frame (the second as body 0 relative to body 1
  about the negative axis) and both are the Tait-Bryan angles of the joint; with three the middle angle belongs to
  neither body, refused. A free translation axis is measured along the axis of the joint frame in body 0, also with
  free rotations;
- a servo constraint with limits (they fight at the limit) and with backlash (the play needs the PD servo) are refused
  by `JointAxisFeatures` itself, as is `servoOffsetUserFunction_t` without `servoOffsetUserFunction`.

The ensemble has 2-6 more items per axis; the cost is that of the connector. If many such joints are needed, or
several driven axes in one joint, `ObjectJointGenericExt` (continuousRotation.md, section 4) would do it in one item,
with `JointAxisFeatures` as its parameter, so the user code stays the same. `ObjectKinematicTree` has minimal
coordinates and is not covered.

Test: createJointAxisFeaturesTest.py - six models (revolute with limits and an impact model, with backlash, bristle
friction and a PD servo by the offset, with a servo constraint and regularized friction; prismatic with limits and
friction; generic with a free rotation and backlash, with a free translation and limits), each built with
`axisFeatures` and by hand from the frames of the joint's markers: the same motion bit for bit; 14 refusals, each
naming its argument; no item added without `axisFeatures`.

### 8.4 Open

1. **Robots** (RG9.29.1, done): `Robot._AddJointConnectors` builds one connector per joint with its friction and
   end stops, mapped by `JointAxisFeatures.ConnectorParameters()` as in the Create functions; the coordinate is the
   node coordinate of the kinematic tree or the relative coordinate marker of the redundant model, so not
   `AddJointAxisFeatures`, which needs two bodies. The friction stays regularized (`frictionRegularization`), as
   robots are often solved explicitly.
2. **A joint given by markers** (RG9.29.3): `itemNumbers` with rigid markers, the joint coordinate by a relative
   coordinate marker of two markers instead of two bodies, so that also a marker of a superelement carries the axis
   features (done, section 8.5).

### 8.5 The joint coordinate of two markers (RG9.29.3, done)

Maintainer 2026-12-04: the names as proposed, the pair of two bodies kept on the markers of bodies, MarkerNodeRigid
included. Done as proposed below; the Create functions name the marker of a body beside a marker
`AxisBodyMarker<i>:<joint name>` (`axisBodyMarkerNumber<i>` in `createInfo`). `GetNumberOfMarkers` and `GetMarkerNumber`
of CMarker name the two markers, so that the marker runs in the main thread where one of them does.

**Two new markers**, beside the two of bodies, which stay:

- `MarkerRelativeRotationCoordinate(markerNumbers=[m0, m1], axis0, localRotation0, localRotation1, offset, nodeNumber)`:
  the rotation of the frame of marker 1 relative to the frame of marker 0 about `axis0`, the formulas of
  `MarkerBodiesRelativeRotationCoordinate` with the frames of the markers instead of those of the bodies
  (`localRotation0/1` turn them, as there, for a marker that the user gave, whose frame is not the joint frame);
  the data node continues the angle beyond $\pm\pi$.
- `MarkerRelativeTranslationCoordinate(markerNumbers=[m0, m1], axis0, offset)`: the translation of the point of
  marker 1 relative to the point of marker 0 along `axis0` of the frame of marker 0.
- Both take two rigid markers, each with position and orientation and their Jacobians: MarkerBodyRigid,
  MarkerNodeRigid, MarkerSuperElementRigid, MarkerKinematicTreeRigid; `CheckPreAssembleConsistency` refuses others,
  and a marker number that is not below their own.

**The coordinates without a change of the system**: the marker computes the global ODE2 coordinates of its two
markers in `AssembleCoordinates` (`ComputeMarkerODE2LTGarray` of each, in marker order, so a superelement marker has
its own part of the coordinates already) and returns them as `GetODE2CoordinateSubset()`, the way the
superelement markers give a part of the coordinates of their object. The coordinate lists of the connectors and
the loads take the subset first, so nothing in CSystem changes. `ComputeMarkerData` calls `ComputeMarkerData` of the
two markers and puts their rotation (or position) Jacobians side by side, as the body markers do with the two
bodies. Its type: Coordinate, with Node and HasPostNewton for the data node of the rotation.

**In the Create functions**: `AddJointAxisFeatures` takes `itemNumbers` instead of `bodyNumbers`, each a rigid body,
a ground object or a rigid marker; a pair with a marker gets the new markers on the markers of the joint, a pair of
two bodies keeps the markers of bodies, so that no result of a model without markers moves. `_CheckJointAxisFeatures`
allows rigid markers. The universal joint the same way, by `localRotation0/1`.

**Tests**: a TestModel with a revolute joint on a marker of an `ObjectFFRFreducedOrder` with `axisFeatures` (spring,
limit, the servo), and a rigid body by MarkerBodyRigid against the markers of bodies (the same motion to round-off);
a mini example for each marker; the refusals (a position marker, a marker added after).

