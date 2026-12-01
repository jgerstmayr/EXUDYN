# Continuous rotations: the output RotationVector, the sensors, ObjectJointGenericExt

A design note, 2026-11-30, for revision1.15 steps RG9.23 (the output and the sensors), RG9.24 (the example of a serial
robot) and option A below (ObjectJointGenericExt, not in the plan). Sections 2 and 3 are the specification with the
decisions of 2026-11-30 (section 5); section 6 the alternatives, of which A1 was chosen and implemented on 2026-12-01
(#3824, #3825), A2 and A3 abandoned; section 7 what the implementation found. It replaces the first form of RG9.22 (#3810:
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

`exu.OutputVariableType.RotationVector`, listed right after `HomogeneousTransformationLocal`, at bit 36, 3 components.
`UserType0` to `UserType3` move to the bits 37 to 40 and stay the last bits of the enum, so that their number can
change later without moving another type. Their integer values change; the sensor files and the Python code use the
names (`special.userTypes`), and `Pybind_manual_classes.cpp` reads the value of `UserType0`, not a number:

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

**The previous value** is the last row of the internal storage: a sensor with `RotationVector` requires
`storeInternal=True`, an error at Assemble that names the sensor and the flag otherwise (the sensor may write a file
as well). At the start of a simulation the sensor starts from the principal value - unless
`solution.sensors.append` (or a restart) is set, or a row was set by `SetSensorStoredData` since the last simulation
(2.3): then it continues from that row. `mbs.GetSensorValues` continues from the previous value without changing it.

**Limitations**, written in the description of the output variable:

- the item must turn less than $\pi$ between two writes of the sensor;
- the axis may change: the candidates lie on the current axis $\mathbf{n}$, and the one closest to
  $\boldsymbol{\theta}_{prev}$ is taken whatever the axis was before. What holds only for a fixed axis is the
  meaning: then $|\boldsymbol{\theta}_c|$ is the angle turned in total, the multi-turn joint angle. For a changing
  axis the value stays continuous, but its length is not a sum of turns, it depends on the path (two motions that end
  in the same orientation can end with different $\boldsymbol{\theta}_c$), and it grows sensitive with the turns:
  with $\boldsymbol{\theta}_c = (\varphi + 2\pi k)\mathbf{n}$, a change $\delta$ of the direction of the axis
  moves $\boldsymbol{\theta}_c$ by about $(\varphi + 2\pi k)\,\delta$, so after $k$ turns a small wobble of the
  axis gives a large change and, beyond $0.9\pi$ per write, the warning. For a revolute joint the axis is fixed up to
  the constraint error; for a free tumbling body the value is of little use after the first turn;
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
- it needs `storeInternal=True` (an error that names it otherwise), as `RotationVector` does;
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

`python/Examples/robotics/serialRobotUR5MultiTurn.py`, built like `serialRobotTSD.py` (the Puma560 in redundant
coordinates by `Robot.CreateRedundantCoordinateMBS`, a `Trajectory` of `ProfileConstantAcceleration`,
`Robot.SetControl` and `PreStepControl` with the static compensation of gravity, `Robot.AddSensors`), but with the UR5
as in the other UR5 examples (`LinkDict2Robot(ManipulatorUR5(), initialConfiguration='model')`, as in
`pathPlanningUR5.py`). Axis 1 and axis 6 turn more than $720°$ (three and five turns), the other axes make a small
motion. It shows how the three ways combine:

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

## 5. Decisions (2026-11-30)

1. The name is `RotationVector` (2.1).
2. The continuation reads the last stored row; `storeInternal=True` is required for a sensor with `RotationVector`
   (2.2).
3. `SetSensorStoredData(sensorNumber, index, row)` with the time in the row, as `GetSensorStoredData` returns it;
   it needs `storeInternal=True` (2.3).
4. `Rotation` gives no warning near $\varphi_y = \pm 90°$; the documentation names the range (2.4).
5. The example uses the UR5 and is built like `serialRobotTSD.py` (3).
6. `RotationVector` follows `HomogeneousTransformationLocal`; `UserType0` to `UserType3` stay the last bits (2.1).

## 6. Before the start: the dependencies, and the alternatives

The specification of section 2 makes the value of `RotationVector` depend on more than the state of the system:

- (a) the same name gives the principal value in `mbs.Get...Output` and the continued value in a sensor;
- (b) the continued value depends on the write times of the sensor (`solution.sensors.writePeriod`, and which steps
  are write times) and on the stored rows (an `append`, a `SetSensorStoredData`, the reset at the start);
- (c) for a changing axis it depends on the path and grows sensitive with the number of turns (2.2).

(c) belongs to the rotation vector itself: no method maps the paths in SO(3) continuously to multi-turn angles about
a varying axis; it is documented, not removed. (a) and (b) are choices, with these options:

- **A1 - `RotationVector` only in sensors** (the option of the maintainer): `mbs.Get...Output` refuses it, with an
  error that points to a sensor with `storeInternal`. Then the name always means the continued value, and (a)
  disappears. Costs: an output variable that the item pages list but the Get functions refuse - the pages need a
  remark, generated from one flag of the output variable, not per item; a user function cannot ask an item for it
  (a `SensorUserFunction` can read the sensor).
- **A2 - continued at every step, stored at the write times**: the sensor updates its previous value at the end of
  every time step (where `MarkerBodiesRelativeRotationCoordinate` updates its data node), not only when it writes.
  The value then depends on the step size instead of the write period, as every other result of the simulation, and
  the limit "less than $\pi$ between two writes" becomes "between two steps", which a sensible step size never
  reaches. The previous value is then a member of the sensor, kept at the end of a simulation, so the continuation
  no longer needs `storeInternal` (only `SetSensorStoredData` does); `append` and a restart continue from the member.
  Costs: one logarithm of a $3\times 3$ matrix per step and sensor, and a sensor with state (reset at the start,
  carried by a restart, untouched by the iterations of the static solver).
- **A3 - the continuation in the model, not in the sensors**: a data node per measured frame, updated in the
  post-Newton step as the marker of section 1 does, with `RotationVector` an output of that item (a small object
  between two markers, or one marker). The sensor reads it and has no memory; the Get functions return the same
  value as the sensor; the value is saved and restored with the other coordinates (a restart, the initial
  coordinates, a solution file). Costs: the user adds an item, as for the marker of section 1; for one frame this is
  close to option A of section 4.

A1 and A2 combine (only in sensors, continued at every step) and remove (a) and (b) with the smallest change of
section 2. A3 is the most general - the value is part of the state - and the most work to use. Recommended: A1 with
A2; A3 only if the value is needed inside the model, where section 1 already has the markers.

**Decision (2026-12-01)**: A1 alone - `RotationVector` only in sensors, continued at the writes from the last stored
row; A2 and A3 are abandoned, as A1 works. The general page of the joints describes the three routes (the marker and
the torsional spring-damper with a data node for the control, the sensor for measuring).

## 7. The implementation (2026-12-01)

- The sensors compute the principal value themselves, from `RotationMatrix` of the item or `HomogeneousTransformationLocal`
  of a connector (`SensorRotationVector` in CSensor.cpp, `EXUlie::LogSO3Vector`); no item lists
  `RotationVector`. The Assemble check of a sensor asks the item for that source; the "not available" messages list
  `RotationVector` where the source exists; the Get...Output errors say that only sensors give it.
  `SensorSuperElement` does not provide it.
- `UserType0` to `UserType3` are at the bits 43 to 46, not 37 to 40: the bits 40 to 42 were taken by
  `StrainPlasticLocal`, `Temperature` and `HistoryLocal`, so the user types were not the last bits before; the bits
  37 to 39 are free.
- The warning: the continued value is the candidate closest to the previous one, so it is never more than $\pi$
  away for a fixed axis; a threshold of $0.9\pi$ would fire only for rotations between $0.9\pi$ and $1.1\pi$ per
  write. The maintainer chose $\pi/2$ (2026-12-01): it fires for $\pi/2$ to $3\pi/2$ per write, often enough that a
  user with a too long write period sees it; a rotation of more than $\pi$ is still aliased. The test uses a write
  period that gives about 3 rad per write.
- The continuation from a row set by `SetSensorStoredData` before a simulation: the solver keeps that row as the
  start (`CSensor::StartContinuation`) before it clears the stored rows; a flag records that a row was set since the
  last start.
- The example `serialRobotUR5MultiTurn.py` uses the feed-forward of the inverse dynamics for both robots (robot B by a
  `LoadCoordinate` on the joint coordinate), and removes the PD control of the UR5 model from robot B, which would
  otherwise add torsional spring-dampers (the model has `Pcontrol` and `Dcontrol`); each robot needs a base marker at
  its base frame. Both robots follow the trajectory alike, to $5 \cdot 10^{-4}$ rad.
