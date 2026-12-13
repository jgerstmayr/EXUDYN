# The robotics submodule

How `exudyn.robotics` is built: the files, the class `Robot` and its two models in an mbs, the kinematic chain in
C++ and its Python twin, the inverse kinematics, the trajectories, the URDF import with the inertias, the models and
their data. What a user does with it is the chapter Robotics of the manual and `tutorialRobotics.ipynb`; the planning
of paths is [robotPlanning.md](robotPlanning.md). The submodule was revised as a whole in revision2026c (RG19); the
analysis, the measurements and the decisions of each step are in the log (exudynRevisionLog2026c.md, the entries RG19.*).

## 1. The files

| file | what |
|---|---|
| `roboticsCore.py` | `Robot`, `RobotLink`, `RobotBase`, `RobotTool` and their visualization classes: the data of a robot, the kinematics, the dynamics, the IK, the creation of the mbs models, the control, the sensors, the dictionary and HDF5 form |
| `motion.py` | the profiles (`ProfilePTP`, `ProfilePolynomial5`, `ProfileConstantAcceleration`, `ProfileLinearAccelerationsList`, the Cartesian profiles linear, circular, screw and spline, `ProfileJointPath`) and `Trajectory`, which joins them with blending |
| `urdfImport.py` | the URDF import (`GetURDFrobotData`, `RobotFromURDFdata`, `ReduceURDFrobotData`, `RobotModelDictFromData`), the meshes and their mass properties, the inertia checks and completion, the collision shapes, the connection to the Robotics Toolbox for Python (`MakeCorkeRobot`, `LoadURDFrobot`) |
| `models.py` | the robots as dictionaries that run without the toolbox and without files: Puma560, UR5, UR10, Franka Emika Panda, Stäubli TX2-90L, KUKA LBR iiwa 14, ANYmal B (Spot comes from the HDF5 data), with named configurations, friction, PD values and simple collision shapes |
| `navigation.py` | path planning and the controllers of mobile robots ([robotPlanning.md](robotPlanning.md)) |
| `utilities.py`, `special.py`, `mobile.py` | helpers; manipulability; mecanum wheels - not revised |
| `rosInterface.py` | the ROS 2 interface (rclpy, imported at the first use): a node per `ROSInterface`, spun by `SpinOnce` in the PreStepUserFunction; the commands of all subscriptions of a robot collected in one `_RobotModel`, written as the offsets of its PD control; stamps from the simulation time. Tested without ROS 2 by `python/testing/rclpyEmulation.py` (`test_rosInterface.py`), whose message definitions are checked against those of rosbags; see [ros2.md](ros2.md) |
| `src/Pymodules/PyKinematicChain.h` | `exudyn.cUtilities.KinematicChain`, the kinematics in C++ |

## 2. Robot and its two models

A `Robot` holds the links (`RobotLink`: joint type, parent, `preHT`, `localHT`, mass, center of mass, inertia,
friction, end stops, PD values, graphics, collision shapes), the base and the tool, and `q0`, the initial
configuration. The link frames: the joint frame of link $i$ is $\Tm_{J,i} = \Tm_{L,parent}\, \Tm_{pre,i}\, \Tm(q_i)$,
its link frame $\Tm_{L,i} = \Tm_{J,i}\, \Tm_{local,i}$; the tool HT is relative to the frame of the last link, after
its `localHT`, as in DH and in the Robotics Toolbox. A tree is a robot whose links name their parent.

`CreateKinematicTree` builds the minimal-coordinate model, one `ObjectKinematicTree` on a generic node, optionally on
a floating base (a free rigid body with a Lie group node, for legged robots); `CreateRedundantCoordinateMBS` builds the
model of rigid bodies and joints. Both give the same control and the same sensors:

- **Control**: `robot.SetControl(trajectory, compensation=None | 'static' | 'dynamic')` keeps the trajectory and the
  compensation in the robot, and `mbs.SetPreStepUserFunction(robot.PreStepControl)` applies the PD control of the links
  to the joint coordinates (the node coordinates of the tree, `MarkerBodiesRelativeRotationCoordinate` between the
  bodies of the redundant model). The static compensation is `StaticTorques`, the dynamic one `InverseDynamics`.
- **Friction and end stops** per link, one `CoordinateSpringDamperExt` on the joint coordinate carrying both, its
  parameters mapped by `JointAxisFeatures.ConnectorParameters` as in the Create functions of the joints; `Robot(...,
  enableEndStops=False)` and `SetJointFriction` for all links.
- **Sensors**: `AddSensors` with a list of output variables per group (joint angles, velocities, torques, ...).

The redundant model has no joint torque loads; `SetControl` actuates its joints.

## 3. The kinematic chain, in C++ and in Python

`exudyn.cUtilities.KinematicChain` (`Robot.GetKinematicChain()` creates it from the data of the robot) computes the
forward kinematics, the Jacobian, the static torques, the inverse dynamics and the inverse kinematics in 1 to 2 us per
call, standalone, without an mbs - for a controller, a PreStep function, the planning of a trajectory and the IK.
`Robot.JointHT`, `LinkHT`, `Jacobian`, `StaticTorques`, `InverseDynamics` and `InverseKinematicsAnalytic` are Python
versions of the same algorithms, cross-referenced, for checking and teaching; kinematicChainTest.py compares the two and
$\Jm\tp m \gv$.

`ObjectKinematicTree` evaluated at zero velocities and accelerations gives the same static forces from the same data,
but needs an mbs, its state and an evaluation of the item; the static torques of a robot therefore come from the chain,
and the dynamic compensation $\Mm \av + \hv$ is the domain of the tree.

## 4. Inverse kinematics

- **Analytic**: 3R, 6R with a spherical wrist and the UR geometry, with the arm configuration (shoulder, elbow, wrist
  signs) selected or kept (`ArmConfiguration`), in the chain and in Python (`InverseKinematicsAnalytic`).
- **Numerical**: Levenberg-Marquardt on the pose error (`InverseKinematicsNumerical` of the chain and of `Robot`); the
  former class `InverseKinematicsNumerical` of roboticsCore.py calls it. The tests run random poses of a 6R robot and of
  the Panda in the work space.

## 5. Trajectories

A `Trajectory` is a list of profiles in joint space or Cartesian space, joined with blending (a blend time or 'auto'),
with a check of the joint velocities and of jumps on position level. The Cartesian profiles evaluate the IK at each
evaluation, with `keepConfiguration` for the arm configuration; `ProfileJointPath` follows the waypoints of a planned
path with blends ([robotPlanning.md](robotPlanning.md)).

## 6. The URDF import and the inertias

`GetURDFrobotData` reads a URDF through the Robotics Toolbox (release 1.5) or, for meshes and collision shapes, the file
directly; fixed links are merged into the joint link above; flipped joints and the friction of `<dynamics>` are taken
(the toolbox does not read friction). `RobotFromURDFdata` creates the `Robot`, which is then saved as dictionary or HDF5
(`GetDictionary`, `SaveToHDF5`, `LoadFromHDF5`, with textures and a format version). `ReduceURDFrobotData` locks joints
(merging their links into the parent, by the parallel axis theorem) or removes links, e.g. the fingers of the Panda.

The inertias: the inertials of the URDF come first, checked by `_InertiaProblems` (positive mass, positive definite,
triangle inequality) and reported per link. A mesh gives the surface, not the interior, so only one density of the
enclosed volume of a link makes sense (`densityForInertiaEstimation`, used only for links without inertial data, around
1 kg/dm^3). Partly given data is completed by `CompleteInertiasFromMeshes`: the inertia of the shape with that density,
scaled to a given mass, then corrected as little as possible to the triangle inequality (`_CorrectedInertia`). The
result is stored with the robot, so the estimate is made once and can be read and corrected.

## 7. The models and their data

`models.py` has, for each robot, the parameters of its URDF (in the joint frames of the URDF, `dhMode='jointFrames'`;
a DH table where teaching needs it) and what a URDF does not give: friction, PD values, named configurations, the source
of estimated values, simple collision shapes. `RobotModelDictFromData` writes the part from the URDF as Python text, and
`test_robotModelsAgainstURDF.py` checks kinematics, masses, centers of mass, inertias and limits of each model against
its URDF (skipped without CommonData_git).

The data: the URDF folders and robots in HDF5 that are too large for the repository are in the repository
`CommonData_git` beside Exudyn (`data/Exudyn/robotics/URDF`, `.../RobotHDF5`); an example that needs them says where
to download them otherwise. The test models use `python/TestModels/testData/urdf`; the robot examples are in
`python/Examples/robotics`, their data in `robotics/data`.
