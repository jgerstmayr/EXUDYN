(sec-robotics)=
# Robotics

`exudyn.robotics` builds robots as multibody systems: serial and tree-like manipulators with their kinematics,
inverse kinematics and dynamics, trajectories, joint control and sensors, robots read from URDF files, mobile robots
with mecanum wheels, and an interface to ROS. A robot is described once, as a `Robot`, and then computed in two ways:
without a model, by the kinematic chain in C++, for planning and control; and as a model of Exudyn, which simulates its
dynamics together with everything else in the system - flexible links, contact, a moving base, a workpiece.

```{figure} /docs/figures/robotStaubliTX2.png
:width: 600px

The Stäubli TX2-90L of `exudyn.robotics.models` with the meshes of its URDF, a gripper and the paths of its tool,
without and with blending at the corners; raytraced, from the example staubliTX2blending.py.
```

## The modules

| module | what it has |
|---|---|
| `exudyn.robotics` (roboticsCore) | `Robot` with `RobotLink`, `RobotBase`, `RobotTool`: the description of a robot, its models, its control, its sensors, saving and loading; `StdDH2HT`, `ModDHKK2HT` |
| `exudyn.robotics.models` | the Puma560, UR5, UR10, Franka Emika Panda, KUKA LBR iiwa 14, Stäubli TX2-90L, a 3R manipulator and the quadruped ANYmal B as dictionaries, with masses, inertias, joint limits, named configurations and, where known, friction; `LinkDict2Robot` |
| `exudyn.robotics.motion` | `Trajectory` and its profiles: point-to-point motions in joint space (constant acceleration, synchronized with limits, polynomials), and paths of the tool (linear, circular, screw, splines), blended |
| `exudyn.robotics.navigation` | path planning among known obstacles: RRT-Connect for serial robots, an occupancy grid with A\* and pure pursuit for mobile robots, see {ref}`sec-robotics-planning` |
| `exudyn.robotics.urdfImport` | robots and their meshes from URDF files, through the Robotics Toolbox for Python, and the meshes alone without it |
| `exudyn.cUtilities.KinematicChain` | the kinematics of a robot in C++: forward kinematics, Jacobian, static torques, inverse dynamics, analytic and numerical inverse kinematics |
| `exudyn.robotics.special` | manipulability measures: velocity, force, stiffness and dynamic manipulability |
| `exudyn.robotics.mobile` | mobile robots on mecanum wheels and their kinematics |
| `exudyn.robotics.utilities` | `AddLidar`: a lidar of rays measured by general contact |
| `exudyn.robotics.rosInterface` | the communication with ROS 1, see {ref}`sec-robotics-ros` |

The functions are listed in the reference manual under the Exudyn Python modules.

## A robot

A `Robot` is a list of links. Each link has a joint - a rotation or translation about the x, y or z axis of its frame
(`'Rz'`, `'Px'`, ...) - and the frame of the joint relative to the link before (`preHT`, or `localHT` as the
Denavit-Hartenberg parameters give it), its mass, center of mass and inertia, the P and D values of the joint control,
optionally friction, joint limits and end stops, and graphics. The base and the tool are frames with graphics, and
gravity acts on all links. A robot is built in one of three ways:

- from a model: `LinkDict2Robot(ManipulatorPuma560())`, with `initialConfiguration` (`'qr'`, `'qz'`, ... or the
  model's own) and `friction=True`;
- link by link, `robot.AddLink(RobotLink(mass, COM, inertia, localHT=StdDH2HT([theta, d, a, alpha]), ...))`, from
  standard or modified Denavit-Hartenberg parameters or from any joint frames; a link may have another parent than the
  link before, for robots with branches;
- from a URDF file, see {ref}`sec-robotics-urdf`.

`robot.SaveToHDF5(file)` and `robot.LoadFromHDF5(file)` store a robot with its graphics and textures, the dict of
`robot.GetDictionary()` and `SetDictionary`; a robot read from a URDF is then loaded without the packages that read
it.

## Kinematics and dynamics without a model

`robot.GetKinematicChain()` gives a `KinematicChain` of `exudyn.cUtilities`, the same data in C++. It computes in a
few microseconds the tool frame (`ToolHT(q)`), the frames of all links, the Jacobian of the tool or of a point of a
link, the joint torques that hold the robot against gravity (`StaticTorques`) and those of the inverse dynamics
(`InverseDynamics(q, q_t, q_tt)`, recursive Newton-Euler). The inverse kinematics is analytic for three geometries -
3 links with two parallel axes, 6 links with a spherical wrist (Puma560, KUKA, Stäubli), 6 links of the UR robots -
with all solutions, sorted by the distance from a reference or selected by the arm configuration (shoulder, elbow,
wrist), and numerical by Levenberg-Marquardt for any serial robot. `Robot` has the same functions in Python, with the
same algorithm, for checking and teaching.

## Models in Exudyn

- `robot.CreateKinematicTree(mbs)` builds the robot in minimal coordinates, one `ObjectKinematicTree` with the joint
  coordinates as its coordinates: the fast model, for the robot alone or on a moving base.
- `robot.CreateRedundantCoordinateMBS(mbs, baseMarker)` builds rigid bodies connected by joints, with a spring-damper
  per joint for the control: the model to which other parts are connected anywhere, such as flexible links, or
  bodies in contact.

Both have the PD control of the joints, the friction and the end stops of the links (`Robot(enableEndStops=True)`,
`SetJointFriction`, `SetEndStops`), one `ObjectConnectorCoordinateSpringDamperExt` per joint as the `JointAxisFeatures`
of the Create functions of the joints, and they compute the same motion. The robot starts in `robot.q0`.

## Trajectories, control and sensors

A `Trajectory` starts at joint coordinates and consists of profiles, each ending at rest:
`ProfileConstantAcceleration` and `ProfilePTP` (point-to-point in joint space, synchronized or with limits of
velocity and acceleration), `ProfilePolynomial5`, and the paths of the tool `ProfileCartesianLinear`,
`ProfileCartesianCircular`, `ProfileCartesianScrew` and `ProfileCartesianSpline`, which keep the arm configuration of
their start and raise where the joint coordinates would jump. `Trajectory.Add(profile, blendTimeWithNext)` lets the
next profile start earlier; the trajectory is then the sum of both motions and passes the via point at a distance that
`GetBlendings` reports. `blendTimeWithNext='auto'` takes the largest overlap in which the blending is not faster than
the profiles, and `blendSpace='cartesian'` sums the motions of the tool instead of the joints, so that the tool
rounds the corner between two lines in their plane.

`robot.SetControl(trajectory, compensation)` and `mbs.SetPreStepUserFunction(robot.PreStepControl)` let the joint
control follow the trajectory, in either model; `compensation='static'` adds the torques against gravity and
`'dynamic'` those of the inverse dynamics. Several robots, or a trajectory repeated in cycles, call
`robot.PreStepControl(mbs, t)` from one PreStepUserFunction of the script. `robot.AddSensors(mbs, [...])` measures the
joint coordinates, velocities and torques, stored for `mbs.PlotSensor`. The full force and torque in a joint of the
kinematic tree - the drive torque about the axis and the loads of the bearing - are measured by `SensorKinematicTree`
with `jointReaction=True` and `ForceLocal`, `TorqueLocal` (see {ref}`sec-overview-sensors-forces` and the example
`serialRobotJointForces.py`).

A typical script, as the notebook below:

```python
robot = LinkDict2Robot(ManipulatorPuma560(), initialConfiguration='qn')
trajectory = Trajectory(initialCoordinates=robot.q0)
trajectory.Add(ProfileConstantAcceleration(qGoal, 0.8))
robot.CreateKinematicTree(mbs)
robot.SetControl(trajectory, compensation='dynamic')
mbs.SetPreStepUserFunction(robot.PreStepControl)
sensors = robot.AddSensors(mbs, [exu.OutputVariableType.Coordinates])
mbs.Assemble()
mbs.SolveDynamic(simulationSettings)
```

```{toctree}
:maxdepth: 1

/docs/generated/notebooks/tutorialRobotics
/docs/generated/notebooks/tutorialPathPlanning
```

(sec-robotics-urdf)=
## Robots from URDF files

`urdfImport.LoadURDFgraphics` and `AddURDFgraphics` read the meshes of a URDF file (STL, and Collada with the colors of
its materials) as the graphics of a `Robot` without further packages, as the TX2-90L of `models.py` does. A whole robot - kinematics, masses and meshes -
is read through the Robotics Toolbox for Python 1.5 (`pip install roboticstoolbox-python`, and pymeshlab for the
meshes): `GetRoboticsToolboxInternalModel('Puma560')` for the URDF models of the toolbox, `LoadURDFrobot(file,
packagePath)` for a URDF or xacro file of a ROS package, and `GetURDFrobotData` for the links as `Robot` needs them; the
links of fixed joints are added to the joint link above them, and a flipped joint keeps its coordinate in a link
frame turned by `flipHT`. The visuals are the meshes and the boxes, cylinders and spheres of the URDF; `baseLinkNames`
names the links fixed to the base; the links are taken with each parent before its children, whatever their order in
the file. The import gives the kinematics of the toolbox for the robots of its data and of the robot
data sets tried (KUKA, Stäubli, ANYmal, Spot, a Mars rover). Many URDF files have no masses or inertias, which a
dynamic model needs: every link reports the problems of its mass and inertia, `densityForInertiaEstimation` gives a link without inertial data those of the solid of its meshes, with one overall density of about 1000 kg/m^3 as a mesh tells nothing of the interior, and `CompleteInertiasFromMeshes` completes partly given data as an estimate and makes it physical. Textured meshes (.dae, .obj) are drawn with
their texture. The models of `robotics.models` run without the toolbox and without files: `ManipulatorUR5`, `ManipulatorFrankaEmikaPanda`, `ManipulatorUR10`,
`ManipulatorKukaLBRiiwa14`, `ManipulatorStaubliTX2_90L` and `QuadrupedANYmalB` hold the values of their URDF in its joint frames, the first two with `useDH=True` also the DH parameters; `RobotModelDictFromData` writes such a list of links from the imported data. The UR5, the Panda and the TX2-90L have simple collision shapes, one or two capsules per link in `'collisionShapes'`, by `FitCapsulesToMesh`. `Robot.GetCollisionModel(obstacles)` gives the collision check of the robot in C++, from the shapes of its links, for path planning. `Robot.CreateKinematicTree(mbs, floatingBase=inertia)` puts the tree on a free rigid body, the base of legged and mobile robots, as in `python/Examples/robotics/quadrupedsFloatingBase.py`. With `userItemCreator=UserItemCreator(mbs)` the robot is the user kinematic tree of {ref}`sec-useritemcreator`, also on a floating base (on Euler parameters): recorded by `creator.Record()`, taken by the {ref}`symbolic system <sec-symbolicsystem>`, and with `PreStepControl` and `AddSensors` as for `ObjectKinematicTree`. `ReduceURDFrobotData` leaves out joints and links in these data, such as the fingers of a gripper: a locked joint merges its link into the link above with its mass and inertia, a removed link goes with all below it. `RobotFromURDFdata` creates the `Robot` from these data, with the joint limits, the tool frame of the
link named by `toolLinkName` and, from the URDF file, the friction of its joints. The example serialRobotURDF.py builds
robots this way. With `collision=True`, `GetURDFrobotData` also reads the `<collision>` elements (box, cylinder, sphere, mesh), and `RobotFromURDFdata` makes them the collision shapes of the links and of the base: a mesh is turned into up to two capsules by `FitCapsulesToMesh`, or into its convex hull. `robot.SaveToHDF5` keeps all of this, so that the robot loads without the toolbox; the test model urdfRobotHDF5Test.py loads a small robot of a URDF
file read with `densityForInertiaEstimation` and `CompleteInertiasFromMeshes` this way.

(sec-robotics-planning)=
## Path planning and navigation

`exudyn.robotics.navigation` plans motions among known obstacles. Planning means finding a motion from a start to a
goal which keeps a distance `margin` from the obstacles; it does not simulate anything, and the planned motion is then
run on a model of the robot by its joint control (`Robot.SetControl`).

**The collision check.** `Robot.GetCollisionModel(obstacles)` holds the collision shapes of the links (capsules,
boxes, convex hulls) and the obstacles, each a `ConvexShape` of `exudyn.cUtilities` with its frame. For joint
coordinates q it places the shapes by the kinematics in C++ and answers `IsFree(q, margin)` and `MinimumDistance(q)`,
a few microseconds per configuration, and `IsEdgeFree(q0, q1, margin, edgeStep)` for the straight motion between two
configurations, checked at steps of at most `edgeStep` in every joint. The shapes of neighboring links overlap by
construction: `excludeCollidingAt=q` leaves out the pairs that overlap at a free configuration q.

**A serial robot.** The planning happens in joint space, where every configuration of the arm is one point:

- `PlanJointPath` finds a path by RRT-Connect: one tree of free configurations grows from the start and one from the
  goal; each step adds a random configuration to one tree, as far as it is free and at most `maxStep` per joint, and
  the other tree grows towards it until it is blocked or the trees connect (with probability `goalBias` towards the
  other tree directly). It needs no grid of the joint space, and works for any number of joints, but its path is a
  zigzag that depends on the random numbers (`seed`); a narrow passage may need many points (`maxIterations`).
- `ShortcutPath` connects random points anywhere on the path directly, where the straight motion is free
  (`iterations` pairs), and then leaves out each waypoint whose neighbors see each other. What remains are the corners
  that the obstacles require.
- `PlanToPose` takes a pose of the tool as the goal: it tries the free solutions of the inverse kinematics, the one
  nearest to the start first, and plans to it by `PlanJointPath`.
- `TrajectoryFromPath` turns the path into a `Trajectory` for `Robot.SetControl`, by `ProfileJointPath`: the corners
  of the path are rounded by curves in joint space, whose size `blendRadius` sets relative to the edges, and the
  velocity along the path is the largest one that the velocity and acceleration limits of the joints allow - slower in
  the curves, without stopping at the waypoints (a time-optimal parametrization of the path). The rounded path leaves
  the checked edges, so it is checked again, and the rounding is made smaller where it would come closer than the
  margin. `Trajectory.FromWaypoints` instead blends point-to-point motions, which accelerate and decelerate
  on each edge.

The straight lines in joint space are curves of the tool. The example `pathPlanningUR5.py` plans one UR5 past a wall,
out of a shelf into another compartment, or through a window, and a second one beside it from a pocket in front of it,
beneath a plate, onto a column behind it; its obstacles are boxes, a cylinder, a capsule, a sphere, a cone and the
convex hull of points - every `ConvexShape` can be an obstacle. The configurations of pick and place come from the
analytic inverse kinematics, the free one nearest to a reference.

```{figure} /docs/figures/robotPathPlanningUR5.png
:width: 500px

The UR5 at the goal behind a wall, after the planned motion: the spheres are the tool positions of the waypoints after
`ShortcutPath`, the green line is the tool path of the trajectory; raytraced, from the example pathPlanningUR5.py.
```

**A mobile robot.** A robot on the floor is planned in the plane:

- An `OccupancyGrid` holds the map in square cells, free or occupied, filled by `AddRectangle`, `AddCircle` or the
  obstacles of a collision model (`AddObstacles`, over a range of heights). `DistanceTransform` gives the distance of
  each cell to the nearest obstacle. `Inflate(radius)` marks the cells closer than the radius of the robot as
  occupied, so that the robot can then be planned as a point.
- `PlanGridPath` finds the shortest path of the cell centers by A\*, with 4 or 8 neighbors; `clearanceWeight` makes
  cells close to the obstacles more expensive, and with `smooth=True` it leaves out waypoints where the straight line
  between the others is free.
- `PlanSE2Path` plans x, y and the rotation by RRT-Connect, with the shapes of the robot, for a robot which only
  passes a narrow space at the right angle.
- A mecanum-wheeled robot follows a `Trajectory` of x, y and phi. A differential drive cannot move sideways: it follows
  `PathWithHeadings`, which turns on the spot at each waypoint, or the path by `PurePursuit`, which steers on the arc
  through the point of the path at the distance `lookAhead` ahead; `DifferentialDriveWheelVelocities` gives the
  velocities of its wheels.

```{figure} /docs/figures/robotNavigation.png
:width: 600px

A mecanum-wheeled robot (blue) and a differential drive (orange) in a room: the floor shows the distance map of the
obstacles, with lines every 0.5 m, and the region not available to the larger robot in salmon; the planned paths with their waypoints and the
simulated paths; raytraced, from the example mobileRobotsNavigation.py.
```

The notebook {doc}`tutorialPathPlanning </docs/generated/notebooks/tutorialPathPlanning>` goes through both.

(sec-robotics-ros)=
## ROS

`exudyn.robotics.rosInterface` exchanges data with ROS 1 (noetic) by rospy: it publishes the state of a simulation
and receives commands, e.g. velocities for a mobile robot. The examples ROSMassPoint.py, ROSTurtle.py and
ROSMobileManipulator.py (with the ROS node in `python/Examples/testData/ROS`) show it. These features and examples are
currently untested: they need a ROS installation, which the tests of Exudyn do not have. Make sure to use Python 3, as
there is no Python 2 support for Exudyn.

## Examples

| example | what it shows |
|---|---|
| serialRobotKinematicTree.py, serialRobotTSD.py | the Puma560 in both models, with control, sensors and plots |
| staubliTX2trajectories.py, staubliTX2blending.py | the TX2-90L with its meshes: profiles of the joints and of the tool, the dynamic compensation, blending, saving the robot as HDF5 |
| serialRobotInverseKinematics.py, InverseKinematicsNumericalExample.py | the tool on a path by the inverse kinematics in every step; the numerical and analytic inverse kinematics |
| serialRobotInteractiveLimits.py | the TX2-90L with its meshes moved by the sliders and buttons of the render window and by the mouse through the analytic inverse kinematics, with end stops |
| serialRobotFlexible.py | a robot on a flexible base of finite elements |
| serialRobotKinematicTreeDigging.py | a robot digging in particles |
| humanRobotInteraction.py | a robot touching an articulated dummy |
| serialRobotURDF.py | robots read from URDF files |
| spotReinforcementLearning.py | learning to walk with the quadruped Spot |
| mobileMecanumWheelRobotWithLidar.py | a mobile robot on mecanum wheels with a lidar |
| pathPlanningUR5.py | the UR5 in three scenes (wall, shelf, window), and a second UR5 picking from a pocket and placing on a column beneath a plate, among obstacles of all convex shapes: collision check, RRT-Connect, a blended trajectory and its simulation, with the planned paths and the sensor traces drawn |
| mobileRobotsNavigation.py | a mecanum-wheeled robot and a differential drive through a room, by A\* and pure pursuit, with the distance map and the planned paths in the renderer and in matplotlib |
| quadrupedsFloatingBase.py | ANYmal and Spot on floating bases, standing on contact spheres |
