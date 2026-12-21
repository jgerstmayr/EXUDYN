# Biomechanics: muscles, ligaments, anatomical joints, human models, OpenSim import

A design note for musculoskeletal models in Exudyn: a Hill-type muscle on a path, ligament laws, coupled anatomical
joints, ready models (arm, leg, knee, simple human) and the import of OpenSim models. New Python module
`exudyn.biomechanics`; the items in C++.

*Sources: C1-C6 of ExudynFeatureSpecs_AnalysisAndObjects_revised.md; the maintainer's list of 2026-12-21 (typical
muscle and ligament models, arm/leg/knee/human models taken from biomechanics libraries, possibly from OpenSim).
Bibliographic details are checked before they are cited.*

## 1. What exists

Rigid bodies, `ObjectKinematicTree` (minimal coordinates for open chains), all standard joints and
`JointAxisFeatures` (limits, passive stiffness, friction), spring-dampers with force user functions, the reeving system
(a rope through points on several bodies - the closest relative of a muscle path), ODE1 nodes, symbolic user items,
contacts with spheres, triangles, surfaces and meshes, the URDF import of `exudyn.robotics` (the pattern of an
importer: data first, then items), inverse dynamics and the kinematic solver (RG13.13, RG13.14). Missing: an actuator
along a path with a muscle law, ligament laws, coupled anatomical joints, models and an importer.

## 2. The path: one kernel for muscles, ligaments and ropes

A path through $n \ge 2$ position or rigid markers (origin, via points, insertion): length
$l = \sum\lvert\pv_{k+1} - \pv_k\rvert$, its rate from the marker velocities; the force $F$ acts at each point along
the unit vectors of the adjacent segments (equal tension, no friction at via points). Written once in C++ and shared
by the muscle, the ligament and the wrapping, and possibly by `ObjectConnectorReevingSystemSprings` (decision B1).

Phase 2: **conditional via points** (active in a range of a joint coordinate) and **moving via points** (position a
function of a joint coordinate) - OpenSim's `ConditionalPathPoint`, `MovingPathPoint`; **wrapping** (C1w) over
obstacles on rigid markers: cylinder (analytic, two tangent points and a helix), sphere (great circle), ellipsoid
(iterative), torus; the obstacle-set method of Garner and Pandy as an alternative. The length then contains the arc
on the obstacle, the forces act on the obstacle's body as well.

## 3. `ObjectConnectorMuscle` (C1): Hill-type muscle

Tension only; one ODE1 state (activation) in a `NodeGenericODE1`, one more for an elastic tendon (phase 2).

- **Activation dynamics**: $\dot a = (u - a)/\tau(u, a)$ with $\tau = \tau_{act}(0.5 + 1.5a)$ for $u > a$,
  $\tau_{deact}/(0.5 + 1.5a)$ otherwise (Thelen 2003); excitation $u(t)\in[0,1]$ from a user function (a controller,
  recorded EMG); the smooth version of De Groote 2016 (tanh blend) for implicit solvers; `activationDynamics=False`:
  $a = u$, no state.
- **Contraction dynamics**: $\tilde l_M = l_M/l_M^{opt}$, $\tilde v_M = \dot l_M/(v_{max}l_M^{opt})$, pennation with
  constant width $l_M\sin\alpha = l_M^{opt}\sin\alpha_{opt}$;
  $F = F_{max}[a f_L(\tilde l_M) f_V(\tilde v_M) + f_{PE}(\tilde l_M) + \beta\tilde v_M]\cos\alpha$.
- **Rigid tendon** (phase 1): $l_M\cos\alpha = l_{MT} - l_T^s$, no state; sufficient where $l_T^s/l_M^{opt}$ is small.
- **Elastic tendon** (phase 2): the fibre length as an ODE1 state from $F_T(\tilde l_T) = F_M\cos\alpha$ (Millard 2012
  equilibrium model with a small damping), or the tendon force as state (De Groote 2016).
- **Curves** (`muscleModel`): `Thelen2003`, `Millard2012` (quintic Bézier), `DeGroote2016` (smooth, $C^\infty$ -
  recommended for implicit integration). Implemented from the published formulas, cited in the description.

Parameters: `markerNumbers`, `maxIsometricForce`, `optimalFiberLength`, `tendonSlackLength`,
`pennationAngleAtOptimal`, `maxContractionVelocity` (10), `activationTimeConstant` (0.01),
`deactivationTimeConstant` (0.04), `muscleModel`, `tendonCompliant`, `fiberDamping` (0.1), `excitationUserFunction`,
`nodeNumbers`. Outputs: `Force`, `Distance` (path length), `Velocity`; fibre length and velocity, activation, pennation,
the active and passive parts as named components of `Info` ([featurePlan1.16.md](featurePlan1.16.md) D4). Drawing: the path as a polyline or
thin cylinders, coloured by the activation.

Tests: isometric force-length against the curves in Python; quick release (force-velocity); the activation step
response; an elbow with one flexor at constant activation: the equilibrium angle against $r(q)F = mgl\sin q$.

## 4. Ligaments (C2)

The same path without activation, with a tension-only law:

- **Blankevoort 1991**: $\varepsilon = (l - l_0)/l_0$; $f = k\varepsilon^2/(4\varepsilon_l)$ for
  $0 \le \varepsilon \le 2\varepsilon_l$ (toe region), $f = k(\varepsilon - \varepsilon_l)$ beyond, 0 in compression;
  damping in tension only;
- **OpenSim `Ligament`**: a force-length curve (spline) scaled by `pcsaForce`, slack length;
- **user function** $(mbs, t, itemNumber, l, \dot l) \to f$, also symbolic.

Parameters: `restingLength` or `referenceStrain` (the strain in the reference configuration, as ligament models are
given), `stiffness`, `toeStrain`, `damping`. **First, without C1**: `CreateLigament` for a straight ligament on
`ObjectConnectorSpringDamper` with a `springForceUserFunction` (small, Python only). Tests: force over strain; a knee
in passive flexion with four ligaments: the anterior drawer stiffness.

## 5. Anatomical joints (C3)

- **Coupled joint** (OpenSim `CustomJoint` with a `SpatialTransform`: up to three rotations and translations, each a
  function of joint coordinates - the knee of gait2392, whose translations follow the flexion by splines):
  `CreateCoupledJoint(mbs, itemNumbers, axes, functions, ...)` on existing items - a generic joint frees the
  coordinates, relative coordinate markers measure them, `ObjectConnectorCoordinateVector` with a user function holds
  the dependent ones at $f(q)$; a C++ joint with spline coupling only if this proves slow.
- **Range of motion**: `JointAxisFeatures` limits (OpenSim `CoordinateLimitForce`).
- **Cartilage contact** (phase 2): the elastic foundation model between two triangle meshes,
  $p = -\frac{(1-\nu)E}{(1+\nu)(1-2\nu)}\ln(1 - \delta/h)$ per triangle - a user contact law of MultiContact
  ([multiContact.md](multiContact.md) section 6) or of `ObjectContactSurfaceSurface`; in [advancedFeatures.md](advancedFeatures.md).

## 6. Models: `exudyn.biomechanics.models` (C4)

Builder functions as in `exudyn.robotics.models`, each returning the items with `createInfo`, with parameters from
open literature (the source cited; no copied model files):

- **arm**: planar 2-DOF arm (shoulder, elbow) with 6 muscles (the structure of arm26); a 1-DOF elbow with biceps,
  brachialis, triceps for tests;
- **leg**: sagittal 3-DOF leg (hip, knee, ankle) with about 9 muscle groups (the structure of gait10dof18musc),
  optionally with foot contact spheres;
- **knee**: tibio-femoral coupled joint + 4 ligaments + patella (phase 2);
- **simple human**: about 15 segments with anthropometric data (de Leva 1996: masses, centres of mass, radii of
  gyration from height and mass), joints with `JointAxisFeatures`, torque-driven - for ergonomics, falls, vehicle
  occupants; leg muscles optional;
- graphics: capsules and ellipsoids, no copied bone meshes.

Tests: mass, centre of mass and degrees of freedom of each model; a static posture under gravity; the muscle-driven
arm against a reference run.

## 7. Models from biomechanics libraries: OpenSim import (C5)

`exudyn.biomechanics.LoadOpenSimModel(fileName, geometryPath=None, useKinematicTree=False)` → model data dict, and
`CreateOpenSimModel(mbs, modelData, ...)` → items; the split of the URDF import (data first, reducible in between).
Pure Python (`xml.etree`); OpenSim itself is not needed.

| OpenSim (4.x) | Exudyn |
|---|---|
| `Body` | `CreateRigidBody` or a link of the kinematic tree |
| `PinJoint`, `SliderJoint`, `BallJoint`, `UniversalJoint`, `WeldJoint`, `FreeJoint`, `PlanarJoint` | revolute, prismatic, spherical, generic, fixed, none |
| `CustomJoint` + `SpatialTransform` | the coupled joint of section 5; `Constant`, `LinearFunction`, `SimmSpline`, `NaturalCubicSpline`, `PolynomialFunction` evaluated in Python (symbolic if needed) |
| `Coordinate` (default, range, locked, clamped) | initial values, limits, a locked coordinate as a constraint |
| `Thelen2003Muscle`, `Millard2012EquilibriumMuscle`, `DeGrooteFregly2016Muscle` | the muscle with the matching `muscleModel` |
| `PathPoint`, `ConditionalPathPoint`, `MovingPathPoint`, `PathWrap` | path markers, phase 2, wrapping |
| `Ligament` | section 4 |
| `CoordinateLimitForce`, `SpringGeneralizedForce`, `CoordinateActuator`, `PointActuator`, `TorqueActuator` | `JointAxisFeatures`, `CoordinateSpringDamperExt`, loads with user functions |
| `HuntCrossleyForce`, `SmoothSphereHalfSpaceForce` | sphere contacts with the Hunt-Crossley impact model |
| `Marker` (motion capture) | `MarkerBodyPosition` + sensors |
| geometry `.vtp`, `.obj`, `.stl` | the existing STL/OBJ readers; a small `.vtp` (VTK XML PolyData) reader |

- Units, gravity, the ground and the frame convention (OpenSim y up) converted; unsupported elements listed in one
  warning (as `ReduceURDFrobotData`).
- Motion files: `.mot`/`.sto` (coordinates) and `.trc` (marker trajectories) readers, to prescribe a motion and for
  inverse kinematics.
- **Libraries of models**: OpenSim's models on SimTK (arm26, gait2392, gait10dof18musc, Rajagopal 2015, the
  upper-extremity models) carry their own licences (many CC BY or Apache 2.0, some restricted): the importer reads the
  user's files; tests use small `.osim` files written for Exudyn. **MuJoCo MJCF** (the MyoSuite models, Apache 2.0;
  tendons with sites and wrapping) by the same data dict, later ([advancedFeatures.md](advancedFeatures.md)). AnyBody models are
  proprietary and not a target.

Tests: a 2-link arm with 1 muscle written as `.osim` - masses, joint positions, path length and muscle force against
hand values; one public model imported without errors, its moment arms against published curves (if the file may be
used).

## 8. Analyses (C6)

- `ComputeMomentArms(mbs, muscles, coordinates)`: $r = -\partial l_{MT}/\partial q$ by numerical differentiation (or the
  virtual-work identity), plotted over the joint angle.
- `StaticOptimization(mbs, muscles, jointTorques, exponent=2)`: per time step the activations minimizing
  $\sum a_i^p$ subject to $\sum_i r_{ij}F_i(a_i) = \tau_j$, $0 \le a \le 1$; linear in $a$ for rigid tendons, numpy
  (active set / Lagrange for $p = 2$; scipy optional). The joint torques from the inverse dynamics (RG13.14).
- Inverse kinematics from `.trc` marker data: least squares of marker distances per frame (Gauss-Newton, the same
  core as `SolveAssembly` of [analysisFeatures.md](analysisFeatures.md), with weights on markers).

## 9. Order and open decisions

Order: `CreateLigament` (Python, small) → the path kernel and C1 with a rigid tendon → C6 → C4 (arm, elbow) → C3
coupled joint → C5 import (bodies, joints, muscles) → wrapping, elastic tendon, moving via points → knee, leg, human
→ MJCF.

| # | question | recommendation |
|---|---|---|
| B1 | one path connector with the force law as an option (muscle, ligament, rope, user) sharing the path with the reeving system - or separate items on a shared path kernel | separate items `ObjectConnectorMuscle`, `ObjectConnectorLigament` on one C++ path kernel; the reeving system keeps its own sheave geometry |
| B2 | first muscle model | De Groote 2016 with a rigid tendon (smooth, implicit solvers); Thelen 2003 for older OpenSim models |
| B3 | OpenSim import scope of the first version | bodies, joints, coupled joints, muscles and via points; wrapping and contact in the second |
| B4 | a plan group "Biomechanics" and the module `exudyn.biomechanics` | yes (approval needed) |
| B5 | which public models as test data (licence) | only self-written `.osim` files in the repository; public ones in an optional test that skips when the file is missing |
