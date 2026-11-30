# Continuous rotations: the output RotationVector, the sensors, ObjectJointGenericExt

A design note, 2026-11-30, for revision1.15 steps RG9.23 (the output and the sensors), RG9.24 (the example of a serial
robot) and option A below (ObjectJointGenericExt, not in the plan). Sections 2 and 3 are the specification the
maintainer decides on; the open decisions are collected in section 5. It replaces the first form of RG9.22 (#3810:
the sensor parameter `continuousRotation` for the output `Rotation`), which is not what the maintainer wants.

## 1. The problem

The rotation of a body, $\mathbf{A}$, and the relative rotation of two joint frames,
$\mathbf{A}_{rel} = \mathbf{A}_{J0}^T \mathbf{A}_{J1}$, are points of SO(3). Every output computed from them alone is
wrapped:

- `Rotation` gives Tait-Bryan angles $(\varphi_x, \varphi_y, \varphi_z)$ of $\mathbf{A} = \mathbf{A}_x(\varphi_x)
  \mathbf{A}_y(\varphi_y) \mathbf{A}_z(\varphi_z)$, reconstructed with $\varphi_x, \varphi_z \in (-\pi, \pi]$ and
  $\varphi_y \in [-\pi/2, \pi/2]$; at $\varphi_y = \pm\pi/2$ the angles are singular. A rotation about the y-axis
  is therefore limited to $\pm 90°$ - it turns back with jumps of $\pi$ in $\varphi_x$ and $\varphi_z$ - and a
  rotation about x or z to $\pm 180°$;
- a rotation vector $\boldsymbol{\theta} = \log(\mathbf{A})$, $\mathbf{A} = \exp(\tilde{\boldsymbol{\theta}})$, has
  $|\boldsymbol{\theta}| \le \pi$, but no singular axis: it is continuous for a rotation about any axis up to $\pi$.

A joint or a body that turns $n$ times cannot be measured by either.

What exists and stays:

- `MarkerBodiesRelativeRotationCoordinate` with a `NodeGenericData` (one coordinate) continues the angle of ONE
  axis at every step (post-Newton step); a connector on it (`ObjectConnectorCoordinate`,
  `ObjectConnectorCoordinateSpringDamper`) drives or controls the axis over several turns
  (sensorContinuousRotationTest). `Robot.CreateRedundantCoordinateMBS` adds this marker per joint
  (`jointCoordinateMarkerList`).
- `ObjectConnectorTorsionalSpringDamper` with the optional `nodeNumber` (a data node) continues its angle the same
  way; `CreateRedundantCoordinateMBS` uses it for the PD control of the revolute joints.
- The joint coordinates of `ObjectKinematicTree` are minimal coordinates, continuous by construction.

## 2. RG9.23 - the output variable RotationVector, continued by the sensors

**No new parameter of the sensors.** The parameter `continuousRotation` of the five sensors,
`GetContinuousRotationFlag`, `mbs.SetSensorContinuousReference` and the Assemble check of RG9.22 are removed; they
were never in a release. The continuation is a property of the new output variable.

### 2.1 The output variable

`exu.OutputVariableType.RotationVector`, listed right after `HomogeneousTransformationLocal` (bit 40; the bits 36
to 39 stay with `UserType0` to `UserType3`), 3 components:

| item | value |
|---|---|
| node, body (at its local position), marker | $\boldsymbol{\theta}$ of its rotation matrix $\mathbf{A}$ (output `RotationMatrix`) |
| connector with `HomogeneousTransformationLocal` | $\boldsymbol{\theta}$ of the relative rotation $\mathbf{A}_{J0}^T \mathbf{A}_{J1}$ of its joint frames |
| `SensorKinematicTree` | $\boldsymbol{\theta}$ of the rotation matrix of the link |

The components of a rotation vector are the same in both frames it relates, $\mathbf{A}\boldsymbol{\theta} =
\boldsymbol{\theta}$: for a body in the body frame and the global frame, for a joint in $J0$ and $J1$ - which is why
the name needs no `Local`, and why the same name serves bodies and connectors, as `Rotation` does.

It is derived in one place from `RotationMatrix`, or from `HomogeneousTransformationLocal` for a connector, as
`HomogeneousTransformation` is derived from `Position` and `RotationMatrix` (`OutputVariable.h`,
`GetConnectorOutputVariable`); the item definitions list it where they list the outputs it is derived from, so the
item pages show it. The connectors with `HomogeneousTransformationLocal` today: `ObjectJointGeneric`,
`ObjectJointRevoluteZ`, `ObjectJointPrismaticX`, `ObjectJointHelicalZ`, `ObjectJointPrismatic2D`,
`ObjectConnectorRigidBodySpringDamper`, `ObjectConnectorLinearSpringDamper`.

**Without a sensor it is wrapped**: `mbs.GetNodeOutput`, `GetObjectOutput`, `GetObjectOutputBody`,
`GetMarkerOutput` have no memory and return the principal value, $|\boldsymbol{\theta}| \le \pi$.

### 2.2 The continuation in the sensors

Every sensor with `outputVariableType=RotationVector` continues its value from its previous write:

- the principal value $\boldsymbol{\theta}$, $\mathbf{n} = \boldsymbol{\theta}/|\boldsymbol{\theta}|$, has the
  candidates $\boldsymbol{\theta}_k = (|\boldsymbol{\theta}| + 2\pi k)\,\mathbf{n}$, $k$ an integer (a negative $k$
  points the other way); the sensor takes the one closest to its previous value $\boldsymbol{\theta}_{prev}$;
- for $|\boldsymbol{\theta}| \to 0$ (the identity, at every full turn) the direction $\mathbf{n}$ is that of
  $\boldsymbol{\theta}_{prev}$;
- a jump $|\boldsymbol{\theta}_c - \boldsymbol{\theta}_{prev}| > 0.9\pi$ between two writes gives the warning
  `sensor.continuousRotation` (once per sensor and simulation): the item turned too fast for the write period
  (`solution.sensors.writePeriod`), whose rows are then ambiguous.

**The previous value** is the last row of the internal storage (`storeInternal=True`), else a member of the sensor
that holds its last write. At the start of a simulation the sensor starts from the principal value - unless
`solution.sensors.append` (or a restart) is set, or a row was set by `SetSensorStoredData` since the last simulation
(2.3): then it continues from that row. `mbs.GetSensorValues` continues from the previous value without changing it.

**Limitations**, written in the description of the output variable:

- the item must turn less than $\pi$ between two writes of the sensor;
- about a fixed axis $\boldsymbol{\theta}_c$ is the angle times the axis, the multi-turn joint angle; for a general
  3D motion it is continuous, but its length is not a sum of turns about the body axes, and two motions that end in
  the same orientation can end with different $\boldsymbol{\theta}_c$;
- the value depends on the write times (a different `solution.sensors.writePeriod` may give another branch for a fast
  tumbling body); the angle inside the model (a spring, a constraint) comes from the markers of section 1, not from
  a sensor.

### 2.3 Setting a row of the stored data

`mbs.SetSensorStoredData(sensorNumber, index, row)`, the counterpart of `GetSensorStoredData`:

- `row` is a row as `GetSensorStoredData` returns it, `[time, value0, value1, ...]`;
- `index` as for a Python list: `0 ... r-1` replaces that row of the $r$ rows, `-1 ... -r` counts from the end; an
  index out of range at the end, `index >= r`, or `-1` with no rows, **appends** the row; an index below `-r` is an
  error;
- the length of `row` must match the stored rows (if there are any) and the size of the output of the sensor;
- it needs `storeInternal=True` (an error that names it otherwise);
- for any output variable - it edits stored data; for `RotationVector` the last row is also the value the sensor
  continues from, so `mbs.SetSensorStoredData(s, -1, [0, 0, 0, 4*pi])` before a simulation lets a joint start at
  two turns, and a second simulation continues the first with `solution.sensors.append=True` or by setting the last
  row of the first.

### 2.4 Documentation

- `theoryRotations.md`, section *Euler angles: Tait-Bryan angles*, and the description of the output variables
  `Rotation` and `RotationVector`: the ranges of 2.1 (`Rotation`: about y $\pm 90°$, about x and z $\pm 180°$,
  singular at $\varphi_y = \pm 90°$), and that `RotationVector` in a sensor gives rotations of any size, with the
  limitations of 2.2;
- the section on sensors (the general part in `itemKindDefinitions.py`): the continuation and `SetSensorStoredData`;
- `revisions.md`: the entry of RG9.22 is replaced by `RotationVector`.

### 2.5 Tests

sensorContinuousRotationTest is rewritten for `RotationVector`: a body spinning about x, y (beyond $\pm 90°$, where
`Rotation` fails) and z, a revolute joint over several turns, the start at $4\pi$ by `SetSensorStoredData`, the
append of a second simulation, the warning of a too long write period, the list semantics of the index; the part with
`MarkerBodiesRelativeRotationCoordinate` and the servo-constraint stays.

## 3. RG9.24 - an example: a serial robot whose axes turn several times

`python/Examples/robotics/serialRobotMultiTurn.py` (a name to be confirmed): a six-axis serial robot (a model of
`exudyn.robotics.models`) as rigid bodies and joints (`Robot.CreateRedundantCoordinateMBS`), where axis 1 and axis 6
turn more than $720°$ (e.g. three and five turns, with a smooth profile) and the other axes make a small motion. It
shows how the three ways combine:

- **the trajectories** by user functions of time (angle and velocity per axis), set in a pre-step user function;
- **the control, variant 1**: an `ObjectConnectorCoordinateSpringDamper` (P and D) between a ground coordinate and
  the joint coordinate of each axis - the `MarkerBodiesRelativeRotationCoordinate` with its data node in
  `jointCoordinateMarkerList`, continuous - with the offset set to the trajectory;
- **the control, variant 2**: the `ObjectConnectorTorsionalSpringDamper` with its data node, which
  `CreateRedundantCoordinateMBS` adds for the PD control, with `offset` and `velocityOffset` set to the trajectory -
  a switch selects the variant;
- **the measurement**: a `SensorObject` with `RotationVector` on each revolute joint, continued over the turns, plotted
  against the trajectory and against the joint coordinate of the marker; and, for comparison, `Rotation` of the same
  joint, which wraps.

A test model with a shorter run checks the tracking error and that the sensor equals the angle of the marker; the
example shows the robot with a SolutionViewer.

## 4. Option A - ObjectJointGenericExt, a joint with modes per axis (not in the plan)

Only if a model needs several driven rotation axes in one joint, modes per axis or actuator outputs beyond what the
markers of section 1 give. A new object beside `ObjectJointGeneric`, with an optional data node:

| mode per axis $i$ (3 translations, 3 rotations of $J0$) | equation | output |
|---|---|---|
| `Free` | $\lambda_i = 0$ | the coordinate, continuous for rotations |
| `Locked` | $g_i = q_i - q_{i,off}$ | the constraint force or torque |
| `Prescribed` (servo-constraint) | $g_i = q_i - q_{i,pres}(t)$, position or velocity level | the force or torque that drives the axis |
| `SpringDamper` | $\lambda_i = 0$, force $k_i(q_i - q_{i,off}) + d_i(\dot q_i - \dot q_{i,off})$ | the force or torque |

with $q_i$ the relative displacement in $J0$ or the continuous rotation coordinate, per axis by Tait-Bryan angles
(well defined while the middle angle stays away from $\pm\pi/2$; for one free rotation there is no singularity) or as
the continued rotation vector of 2.2. Further, each optional: the prescribed values as parameters (`offset`,
`offset_t`) beside the user functions, the actuator outputs and the mechanical power, end stops and friction on free
axes, the number of turns as an output. About the size of `ObjectJointGeneric` plus
`ObjectConnectorCoordinateSpringDamperExt`; a Create function adds the data node.

## 5. Open decisions

1. The name: `RotationVector` (recommended, 2.1: the same components in both frames) or `RotationVectorLocal`.
2. The memory of the continuation: the last stored row with `storeInternal`, else a member (recommended, 2.2), or
   `storeInternal` required for `RotationVector` sensors.
3. `SetSensorStoredData(sensorNumber, index, row)` with the time in the row (recommended, as `GetSensorStoredData`)
   or `(sensorNumber, values, time, index=-1)`; and whether it should also work without `storeInternal` for
   `index=-1`, setting only the value to continue from.
4. Whether `Rotation` of a sensor should warn when $|\varphi_y|$ comes close to $90°$ (not proposed: the
   documentation names the range).
5. The example: the robot model, the number of turns, the name.
