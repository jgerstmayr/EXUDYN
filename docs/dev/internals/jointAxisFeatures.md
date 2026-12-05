# Joint axes inside: JointAxisFeatures, the coordinate connector with stops and backlash

How the drive, the limits, the backlash and the friction of a joint axis are built: the contact law and the switching
of `ObjectConnectorCoordinateSpringDamperExt`, the relative coordinate markers that give the joint coordinate, the
class `JointAxisFeatures` and the argument `axisFeatures` of the Create functions of the joints, the robots, and the
angles over many turns. For whoever changes the connector, the markers or the Create functions; the parameters and
equations are on the item pages, the user side on the general page of the joints (*The rotation of a joint over
several turns*).

## 1. Files

| file | contents |
|---|---|
| `src/ImplObjects/CObjectConnectorCoordinateSpringDamperExt.cpp` | the force (`ComputeSpringForceRelative`), the friction (`ComputeFrictionForce`), the stops and flanks (`ComputeStops`, `ComputeLimitStops`, `ComputeBacklash`), `RecommendStepToSwitch`, `PostNewtonStep` |
| `src/ImplObjects/ContactPrimitiveForce.h` | `ContactImpactDampingFactor`: the factor of the impact models, shared with the contacts |
| `src/System/checkPreAssembleConsistenciesObjects.cpp` | the check of the connector: the data node and its size, the bristle friction, the backlash, the impact model |
| `src/System/evaluateUserFunctions.cpp` | the calls of `springForceUserFunction` and `postNewtonStepUserFunction` |
| `src/ImplMarkers/CMarkerRelativeRotationCoordinate.cpp`, `CMarkerRelativeTranslationCoordinate.cpp` | the joint coordinate between two rigid markers |
| `src/System/checkPreAssembleConsistenciesMarkers.cpp` | `RelativeMarkersAreRigid`: the markers of the relative coordinate markers |
| `definitions/itemDefsObjects.py`, `itemDefsMarkers.py` | the parameters, descriptions and `GetDataVariablesSize` of the connector; the markers |
| `python/exudyn/rigidBodyUtilities.py` | `JointAxisFeatures` (in `exudyn.utilities`) |
| `python/exudyn/misc/mainSystemExtensions.py` | `AddJointAxisFeatures`, `_CheckJointAxisFeatures`, `_JointAxisGroundMarker`; `axisFeatures` of `CreateRevoluteJoint`, `CreatePrismaticJoint`, `CreateGenericJoint` |
| `python/exudyn/robotics/roboticsCore.py` | `Robot._AddJointConnectors`, `_HasJointConnector` |
| `src/System/CSensor.cpp`, `src/Solver/CSolverBase.cpp` | the output `RotationVector` of the sensors and its continuation (section 8) |

## 2. The connector: force and data coordinates

The connector acts on $q = f_1 q_{m1} - f_0 q_{m0}$, $v = f_1 v_{m1} - f_0 v_{m0}$ (`factor0`, `factor1`) with

$$f = k\,(q - x_{off}) + d\,(v - v_{off}) + f_{friction} + f_{limits} + f_{backlash}.$$

- **The backlash** $b$ lies about the offset, the flanks at $e = q - x_{off} = \pm b/2$; with the flank state
  $d_{bl}$ (the signed penetration, 0 inside the play)
  $$f_{backlash} = \begin{cases} \max\big(0,\; k_b (e - b/2) + d_b (v - v_{off})\big) & d_{bl} > 0 \\
  \min\big(0,\; k_b (e + b/2) + d_b (v - v_{off})\big) & d_{bl} < 0 \\ 0 & d_{bl} = 0 \end{cases}$$
  `stiffness` and `damping` act everywhere - inside the play they are the remaining stiffness and damping, 0 for a
  free play - and $k_b$, $d_b$ (`backlashStiffness`, `backlashDamping`) are added at the flanks, as
  `limitStopsStiffness`/`Damping` at the stops, so the mesh stiffness is $k + k_b$. The play moves with the offset:
  a massless drive (a connector between ground and load, `offset` the set value, `velocityOffset` its rate) has its
  play between motor and load, and the flank damping and the step to the flank use $v - v_{off}$.
- **A gear stage** between two shafts: `factor0` $= 1/n$, `factor1` $= 1$, so $q$ and $b$ are load angles; a
  circumferential backlash $j_t$ on the pitch circle $r_1$ of the load gear gives $b = j_t / r_1$
  (`exudyn.machines.InvoluteGear` has $j_t$ as `backlash`); an external mesh has `factor0` $= -1/n$.
- **The limit stops** (absolute values of $q$) and the play coexist in one connector. With $k = 0$ and no mass on one
  side of the play the system is singular inside the play.
- **The friction**: with `frictionProportionalZone` $\neq 0$ the regularized friction, without a state; with
  `frictionProportionalZone` $= 0$ and `dynamicFrictionForce` or `staticFrictionOffsetForce` the bristle model, a
  sticking spring-damper $k_\mu$, $d_\mu$ (`stickingStiffness`, `stickingDamping`) switched to sliding in the
  PostNewton step. `viscousFrictionFactor` $f_{\mu,v}$ is part of both laws (in the bristle model of the sliding
  force); without dry friction and with `frictionProportionalZone` $= 0$ it acts alone as a damping $f_{\mu,v}\,v$,
  without data node and switching, so `JointAxisFeatures` takes `viscousFriction` alone.

The data node (`NodeGenericData`) holds the states; its size depends only on the parameters
(`GetDataVariablesSize`):

| data coordinate | content | present |
|---|---|---|
| 0, 1 | the friction state (0 sticking, else the sliding force) and the last sticking position | always (3 or more) |
| 2 | the state of the limit stops: 0 free, $<0$ at the lower, $>0$ at the upper stop | always (3 or more) |
| 3 | the flank state $d_{bl}$ | with backlash (4) |
| 4, 5 | the impact velocity of the limit stops and of the flanks | with an impact model and stops or backlash (6) |

The size is used only by the consistency messages and the check; the LTG lists take the size of the node. The check
at Assemble requires a data node for limit stops, backlash, the bristle friction or a `postNewtonStepUserFunction`,
with exactly the size of the built-in law, more only with a `postNewtonStepUserFunction`, any size with both user
functions; the force computation checks the size again for a parameter changed after Assemble. The
`springForceUserFunction` gets only scalars, so the user functions, Python or symbolic, do not depend on the size.

## 3. Stops and flanks: switching and the contact law

The contact part of a stop or flank is clamped to its side - $\max(0,\cdot)$ at the upper, $\min(0,\cdot)$ at the
lower - so a stop pushes and never pulls, and a damped stop releases when its force is zero, before the penetration
is zero. The state is frozen during the Newton iterations; `PostNewtonStep` switches it with the force error of the
switch as the discontinuous error and recommends the step to the switch (`RecommendStepToSwitch`, with the velocity
relative to the stop); the Jacobian is the local numerical one with the frozen state, which also handles the kink of
the clamp. The limit stops and the flanks share `ComputeStops`. Only the bristle friction is switched there; the
regularized friction has no state.

**The impact models** (`impactModel`: `Linear` 0, the default; `HuntCrossley` 1; `GonthierCarvalhoMartins` 2), with
`restitutionCoefficient` $e$ and `minimumImpactVelocity`, are those of `ObjectContactCoordinate` and the sphere and
primitive contacts, one law for the stops and the flanks. With the depth $\delta$, its rate $\dot\delta$ and the
stiffness and damping $k_s$, $d_s$ of the stop:

$$f_s = \max\big(0,\; k_s\delta + d_s\dot\delta - \lambda\,\delta\,\dot\delta\big), \qquad \lambda = \frac{k_s}{v_-}\,c(e),$$

$c(e)$ the factor of the model, 0 for `Linear`. $\lambda$ is computed in one place, `ContactImpactDampingFactor`,
which `ContactPrimitiveForce`, `ObjectContactCoordinate`, `ObjectContactSphereSphere`, `ObjectContactSphereTorus` and
this connector call. The stiffness $k$ of the connector is not part of the law. The impact velocity $v_-$ is a data
coordinate per stop set: `PostNewtonStep` writes $|v|$ (at a flank $|v - v_{off}|$) when the frozen state was free
and the new one is in contact - the iteration with the free state computed the step without the stop, so $v$ is the
speed of the approach, and with `useRecommendedStepSize` the step ends at the contact - and it is kept until the next
contact. A contact present from the start has $v_- = 0$ and the linear law, unless `minimumImpactVelocity` $> 0$.
`GonthierCarvalhoMartins` needs $e > 0$, which the check requires.

Measured (coordinateSpringDamperExtImpactModelTest.py, 1 kg at 1 m/s on a stop of $10^5$ N/m, $d_s = 0$, steps of
$10^{-4}$ with the recommended step), the error of the rebound ratio against $e$: Gonthier/Carvalho-Martins $e = 0.8$:
$8\cdot 10^{-5}$, $e = 0.5$: $5\cdot 10^{-4}$ (stop, flank, and a flank moving with the offset at 0.2 m/s), $e =
0.2$: 2.3 % (the Gonthier branch below $e = 1/3$ is approximate); Hunt-Crossley $e = 0.95$: 0.25 %. The rebound of the
Kelvin-Voigt contact released at zero force is within 0.25 % with steps of $10^{-4}$ (a pulling damper gives 12 % less).

**The PostNewton user function** `postNewtonStepUserFunction(mbs, t, itemNumber, displacement, velocity, offset,
velocityOffset, dataCoordinates, dataCoordinatesStartOfStep)` returns $[\varepsilon_{PN}, \Delta t_{recom}, d^k]$
($2 + n_d$ values), the convention of `ObjectConnectorUser` and `ObjectGenericDAE`; a wrong size is refused. It
replaces the built-in switching (friction, stops, backlash), as `springForceUserFunction` replaces the built-in law;
the force of a custom state comes from the `springForceUserFunction`, which reads the state by
`mbs.GetNodeOutput(nodeNumber, Coordinates)`. Its symbolic form comes from the generator.

A sensor written inside a step (the multiples of the write period) interpolates the coordinates but takes the data
coordinates of the end of the step, so a connector force sampled inside a step that switched a flank shows the force
of the new state; the tests sample at the ends of the steps.

## 4. The joint coordinate: the relative coordinate markers

`MarkerBodiesRelativeRotationCoordinate` and `MarkerBodiesRelativeTranslationCoordinate` measure between two bodies;
`MarkerRelativeRotationCoordinate(markerNumbers, axis0, localRotation0, localRotation1, offset, nodeNumber)` and
`MarkerRelativeTranslationCoordinate(markerNumbers, axis0, offset)` between two rigid markers - `MarkerBodyRigid`,
`MarkerNodeRigid`, `MarkerSuperElementRigid`, `MarkerKinematicTreeRigid` - so that also a marker of a superelement
carries a joint axis. The rotation marker gives the rotation of the frame of marker 1 relative to the frame of marker 0
about `axis0`, the frames turned by `localRotation0/1`; the translation marker the translation of the point of marker
1 relative to that of marker 0 along `axis0` of the frame of marker 0. `RelativeMarkersAreRigid` refuses other
markers and a marker number that is not below the marker's own.

- **The coordinates without a change of the system**: `AssembleCoordinates` computes the global ODE2 coordinates of
  the two markers (`ComputeMarkerODE2LTGarray` of each, marker 0 first) and the marker returns them as
  `GetODE2CoordinateSubset()`, the way the superelement markers give a part of the coordinates of their object; the
  coordinate lists of the connectors and loads take the subset first, so nothing in CSystem changes.
  `ComputeMarkerData` calls `ComputeMarkerData` of the two markers and puts their rotation (or position) Jacobians,
  projected on the axis, side by side. `GetNumberOfMarkers` and `GetMarkerNumber` name the two markers, so that the
  marker is evaluated in the main thread where one of them is.
- **The angle over turns**: the angle is `atan2` in $(-\pi, \pi]$; with `nodeNumber`, a `NodeGenericData` of one
  coordinate, it is continued from the value of the start of the step (`EXUmath::ContinuousAngle`), and
  `PostNewtonStep` writes the continued value of the converged step. The continuation needs less than half a turn per
  step.

## 5. JointAxisFeatures and axisFeatures

`JointAxisFeatures` is a plain class with a validating constructor (as `TreeLink`), not a dataclass, since the utility
documentation is generated from the `__init__` arguments. Its fields are named for the joint, each documented with the
parameter of the item it sets: `stiffness`, `damping`, `offset`, `velocityOffset`; `limitsLower`/`Upper`/`Stiffness`/
`Damping` (`limitStops...`, with `useLimitStops`); `backlash...`, `impactModel`, `restitutionCoefficient`,
`minimumImpactVelocity`, `stickingStiffness`, `stickingDamping`, `exponentialDecayStatic`, `frictionProportionalZone`
(the same names); `dynamicFriction` (`dynamicFrictionForce`), `staticFriction` (`staticFrictionOffsetForce`),
`viscousFriction` (`viscousFrictionFactor`); `servoOffsetUserFunction`(`_t`) (the `offsetUserFunction`(`_t`) of the
servo constraint). `ConnectorParameters()` is the one place of the mapping to the connector, `NumberOfDataCoordinates()`
the size of its data node (0, 3, 4 or 6), `HasConnector()`, `HasServo()`, `HasLimits()` select the items. A limit on
one side leaves the other `None`, which the connector gets as `exudyn.cMath.maxFloat` (`-maxFloat` below), the largest
number of `Real`.

**The checks** (`Check(where)`, in the constructor and again in the Create function, so a field changed after the
construction is checked too): the types of the items (Real, UReal, PReal), $0 < e \le 1$, `impactModel` an
`exu.ContactImpactModel` or 0, 1, 2, lower $\le$ upper, the user functions callable; refused are a servo constraint
with limits (they fight at the limit) or with backlash (the play needs the PD servo), `servoOffsetUserFunction_t`
without `servoOffsetUserFunction`, limits without `limitsStiffness`, a backlash without `backlashStiffness` and dry
friction of the bristle model without `stickingStiffness` - each naming its field.

**`AddJointAxisFeatures(mbs, jointName, itemNumbers, localPosition0, localPosition1, localRotation0, localRotation1,
axisIndex, features, suffix, rotationInFrame1)`** (exudyn.misc.mainSystemExtensions) adds the items of one axis of a
joint frame; the Create functions call it after the joint, and a user calls it for a joint built otherwise. For axis
$i$ (0, 1, 2 the translations, 3, 4, 5 the rotations of the joint frame) it adds:

| item | name | when |
|---|---|---|
| the joint coordinate: `MarkerBodiesRelative...Coordinate` between two bodies, `MarkerRelative...Coordinate` where a rigid marker is given; a rotation with a `NodeGenericData` of 1 coordinate | `AxisCoordinate:<joint>`, `AxisCoordinateData:<joint>` | always |
| a `MarkerBodyRigid` at the joint frame of a body beside a given marker | `AxisBodyMarker<i>:<joint>` | a body paired with a marker |
| `NodePointGround` and `MarkerNodeCoordinate`, one per system, found by name | `JointAxisGround`, `JointAxisGroundCoordinate` | the first time |
| `ObjectConnectorCoordinateSpringDamperExt` (marker 0 the ground, marker 1 the axis), its data node of `NumberOfDataCoordinates()` | `AxisConnector:<joint>`, `AxisConnectorData:<joint>` | a spring-damper, limits, backlash or friction |
| `ObjectConnectorCoordinate` with `offsetUserFunction`(`_t`) | `AxisServo:<joint>` | `servoOffsetUserFunction` |

`<joint>` is the name of the joint, the automatic one (`object5`) if none is given; the generic joint puts the axis
index before the colon (`AxisConnector5:<joint>`). The returned dict, with the suffix, is the `createInfo` of the joint
(`axisMarkerNumber`, `axisNodeNumber`, `axisConnectorNumber`, `axisConnectorNodeNumber`, `axisServoNumber`,
`axisBodyMarkerNumber0/1`; [itemHandles.md](itemHandles.md) section 4). The joint frame enters the coordinate marker
as `localRotation0/1` (a rotation, `axis0` the axis of the frame) or as `axis0` in the frame of item 0 (a
translation), so the coordinate is 0 in the reference configuration. A pair of two bodies keeps the markers of bodies,
so that no result of a model without markers moves.

**The Create functions** check everything before the first item is added, so a refused joint adds nothing
(`_CheckJointAxisFeatures`): `axisFeatures` a `JointAxisFeatures` (revolute, prismatic) or a dict `{axis:
JointAxisFeatures}` (generic); the items rigid bodies or ground objects (`ObjectIndex` of `RigidBody` or `Ground`) or
rigid markers; for the generic joint the axis free (`constrainedAxes[axis] = 0`), and a rotation axis only with one or
two free rotations. With two (a universal joint) the first free axis turns with body 0 and the second with body 1, as
the joint keeps them perpendicular, so each angle is measured in its own frame - the second as item 0 relative to
item 1 about the negative axis (`rotationInFrame1`) - and both are the Tait-Bryan angles of the joint; with three the
middle angle belongs to neither body, refused. A free translation is measured along the axis of the joint frame in
item 0, also with free rotations.

The ideal joints stay constraints without drives or friction; the axis adds 2 to 6 items, and the cost is that of the
connector. `ObjectKinematicTree` has minimal coordinates and is not covered; the robots below put the connector on its
node coordinate.

## 6. The robots: one connector per joint

`Robot.CreateKinematicTree` and `Robot.CreateRedundantCoordinateMBS` (`_AddJointConnectors`) add one
`ObjectConnectorCoordinateSpringDamperExt` per joint that has friction or end stops (`_HasJointConnector`), mapped by
`JointAxisFeatures.ConnectorParameters()` as in the Create functions: the viscous friction of the link is the
`damping`, the Coulomb friction `dynamicFriction`, regularized by `frictionRegularization` (robots are often solved
explicitly), the end stops the limits. The coordinate is a `MarkerNodeCoordinate` of the node of the kinematic tree, or
the relative coordinate marker of the joint in the redundant model (`jointCoordinateMarkerList`), so not
`AddJointAxisFeatures`, which needs two bodies or markers. The connectors are returned as `jointConnectorList`, per
link the connector or `None`. [robotics.md](robotics.md) describes the two models.

## 7. Decisions

| decision | reason |
|---|---|
| backlash as three parameters of the existing connector (`backlash`, `backlashStiffness`, `backlashDamping`), the play about the offset | joint limits and play in one item; a flag `limitStopsRelativeToOffset` on the stops could not have both |
| a 4th data coordinate only with backlash, the 5th and 6th only with an impact model | nothing depends on a fixed count of 3 (checked: the LTG lists, the user functions, the symbolic recording, the robots, the solution file); old models keep their nodes |
| stops that never pull, without a parameter | as the contacts; a pulling damper holds a body at a stop it leaves |
| the impact velocity as a data coordinate, not the start-of-step state | a contact lasts many steps, and the velocity at its start is gone after the first |
| `impactModel`, not `contactModel` | `contactModel` is the integral or point model of `ObjectContactCurveCircles`; the law of the impact is `impactModel` in every contact item |
| not taken: a `springForceUserFunction` with a regularized dead zone | no state and no step recommendation; still the way for explicit solvers that should not switch |
| not taken: two `ObjectContactCoordinate`, one per flank | no gear ratio and no moving centre |
| not taken: an `ObjectConnectorGear` (mesh friction, efficiency, varying mesh stiffness) | only if mesh friction is asked for |
| not taken: switching parameters in a PreStepUserFunction | one step late, no error control |
| `JointAxisFeatures` in `exudyn.utilities`, no module `exudyn.joints`; unique argument names, no sub-structures | one flat list of fields, each with the parameter it sets |
| the joint coordinate of two markers by two new markers beside those of bodies, which stay | a pair of bodies keeps its results; the markers compose the coordinates of their markers without a change of CSystem |
| one connector per robot joint for friction and end stops | one data node, one switching; a second connector for the stops doubled the items |

## 8. Angles over many turns: the sensor output RotationVector

Besides the joint coordinate (section 4) and `ObjectConnectorTorsionalSpringDamper` with a data node, a sensor with
`outputVariableType = RotationVector` measures a rotation of any size. Only sensors give it: the `mbs.Get...Output`
functions refuse it, so the name always means the continued value.

- `SensorRotationVector` (CSensor.cpp, also called by `CObjectKinematicTree` for `SensorKinematicTree`) computes the
  principal value $\boldsymbol{\theta}$ by `EXUlie::LogSO3Vector` from `RotationMatrix` of a node, body or marker, or
  from `HomogeneousTransformationLocal` of a connector; no item lists `RotationVector` as its output, and the check of
  a sensor asks the item for that source. `SensorSuperElement` does not give it.
- `CSensor::ContinueRotationVector` takes, of the candidates $(|\boldsymbol{\theta}| + 2\pi k)\,\mathbf{n}$, the one
  closest to the last stored row (so `storeInternal = True` is required); at a full turn, $|\boldsymbol{\theta}| \to
  0$, the axis is that of the previous value. It returns false for a change of more than $\pi/2$, which the writing of
  the sensors in `CSolverBase` turns into the warning `sensor.rotationVectorWritePeriod`: it fires for $\pi/2$ to
  $3\pi/2$ per write, so a too long write period is seen.
- `CSensor::StartContinuation(append)` at the start of every simulation but a restart: with `append` the stored rows
  continue; otherwise a row set by `SetSensorStoredData` since the last start is kept as the start value before the
  rows are cleared, and the simulation starts from it, else from the principal value. `mbs.GetSensorValues` continues
  from the last row without storing.

Not taken: continuing at every step instead of at the writes (a sensor with a state of its own), and the continuation
as a data node of an item that `RotationVector` would be an output of (the user adds an item, as for the marker of
section 4); the sensor alone works, and the markers serve inside the model.

## 9. Tests and examples

| test (python/TestModels) | what |
|---|---|
| coordinateSpringDamperExtBacklashTest.py | the force law across the play for $k = 0$ and $k > 0$; the play about a ramped offset, a load at rest on the flank, $e = -(\tau + k_b b/2)/(k + k_b)$; limits and play in one connector |
| coordinateSpringDamperExtBacklashOscillationTest.py | free play, $T = 2b/v_0 + 2\pi\sqrt{m/k_b}$: $2\cdot 10^{-4}$ with, $2\cdot 10^{-3}$ without the recommended step |
| coordinateSpringDamperExtBacklashGearTest.py | a gear stage $n = 4$ with a stick-slip load: the hysteresis $b + 2 f_d/k_b$ ($4\cdot 10^{-7}$), the lost motion of the motor |
| coordinateSpringDamperExtStopsNoPullTest.py | a stop and a flank that never pull |
| coordinateSpringDamperExtImpactModelTest.py | the impact models at a stop and a flank, also a moving one: the rebound ratio is $e$ |
| coordinateSpringDamperExtPostNewtonUserFunctionTest.py | the built-in limit stops by the two user functions, Python and symbolic, bit for bit |
| coordinateSpringDamperExt.py, coordinateSpringDamperExtLimitStopStepTest.py, coordinateSpringDamperExtVelocityOffsetTest.py | stops with damping, the stops in the frozen state, the velocity offset |
| createJointAxisFeaturesTest.py | revolute, prismatic and generic joints with `axisFeatures` against the same items added by hand: the same motion bit for bit; the refusals, each naming its argument; no item without `axisFeatures` |
| jointAxisFeaturesMarkersTest.py | joints given by markers (a turned `MarkerBodyRigid`, a `MarkerNodeRigid`) against the bodies; a reduced flexible rotor on a `MarkerSuperElementRigid` with a spring, a limit and a torque |
| robotFrictionEndStopsTest.py | the friction and end stops of the robots |
| sensorContinuousRotationTest.py | `RotationVector` of bodies and a joint over several turns, the start by `SetSensorStoredData`, append, the warning |

Examples: `gearBacklash.py`, `jointAxisFeatures.py`, `robotics/serialRobotUR5MultiTurn.py`; the mini examples of the
four relative coordinate markers.
