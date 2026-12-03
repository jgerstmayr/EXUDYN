# ROS 2: the transition of exudyn.robotics.rosInterface and the ROS examples

A design note, 2026-12-03, for revision1.15 step RG11.15 (#2511): a proposal, to be decided by the maintainer. How the
interface and the examples are tested without a full ROS installation: [ROS2tests.md](ROS2tests.md).

## 1. What exists

- `python/exudyn/robotics/rosInterface.py` (324 lines, 2023, M. Sereinig, P. Manzl): class `ROSInterface` on **ROS 1
  noetic** by `rospy`. At its creation: `rospy.init_node`, the topic namespace `/exudyn/`, six publishers (simulation
  time `std_msgs/Time`, a `String`, `geometry_msgs/Twist`, `PoseStamped`, `WrenchStamped`, the system state as
  `Float64MultiArray`); `InitPublisher`, `InitSubscriber` with a generic callback that stores the last message;
  `PublishPoseUpdate`, `PublishTwistUpdate` (of a node or a body), `PublishSystemStateUpdate`, each limited by a send
  interval; `CheckROSversion` from the environment variables. The user derives a class and calls the publishers from a
  PreStepUserFunction.
- Examples: `ROSMassPoint.py`, `robotics/ROSTurtle.py` (turtlesim, a launch file, an STL), `robotics/ROSMobileManipulator.py`,
  with the ROS nodes in `python/Examples/testData/ROS/` (`ROSControlTurtleVelocity.py`, `ROSControlMobileManipulator.py`).
- robotics.md, section ROS: untested, they need a ROS installation. The tests import nothing of it
  (`allExudynModulesTest.py` skips it).
- Small defects found while reading: the topic names `SimiulationTime` and `Wrensh`; the intervals commented as `ms`
  are seconds; `PublishPoseUpdate` stamps with `rospy.Time.now()` (wall time), not the simulation time.

ROS 1 noetic reached its end of life in May 2025; current are ROS 2 Jazzy (LTS, Ubuntu 24.04, Python 3.12, supported
to 2029) and the LTS release of 2026 (check its name and Python version at the start of the work). ROS 2 runs on
Ubuntu, Windows 10/11 and macOS (the latter tier 3), and in conda environments by RoboStack ([ROS2tests.md](ROS2tests.md)).

## 2. What changes from rospy to rclpy

| ROS 1 (`rospy`) | ROS 2 (`rclpy`) |
|---|---|
| `rospy.init_node(name, anonymous=True)` | `rclpy.init()`; `node = rclpy.create_node(name)` (or a class derived from `rclpy.node.Node`) |
| `rospy.Publisher(topic, Type, queue_size=10)` | `node.create_publisher(Type, topic, 10)` (QoS depth 10, or a `QoSProfile`) |
| `rospy.Subscriber(topic, Type, callback)` | `node.create_subscription(Type, topic, callback, 10)` |
| callbacks in a thread of rospy | callbacks only when the node is spun: `rclpy.spin_once(node, timeout_sec=0)` in the PreStepUserFunction |
| `rospy.get_time()`, `rospy.Time.now()` | `node.get_clock().now()`; a message stamp `node.get_clock().now().to_msg()`; for simulation time a `/clock` publisher (`rosgraph_msgs/Clock`) and `use_sim_time` |
| `rospy.get_param('/node/name')` | `node.declare_parameter('name', default)`, `node.get_parameter('name').value` |
| `std_msgs/Time` | does not exist; `builtin_interfaces/Time` |
| `rospy.loginfo` | `node.get_logger().info` |
| catkin, `.launch` XML, `rosrun` | colcon / ament_python, launch files in Python, `ros2 run`, `ros2 launch` |
| ROS master (`roscore`) | none: discovery by DDS (or Zenoh); on one machine `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` |

The message packages (`geometry_msgs`, `std_msgs`, `sensor_msgs`) have the same names and fields; only `Time` moves.
turtlesim exists in ROS 2 (`ros2 run turtlesim turtlesim_node`, topic `/turtle1/cmd_vel`).

## 3. The proposal

1. **`exudyn.robotics.rosInterface` becomes ROS 2** (rclpy), with the class name `ROSInterface` and the same functions,
   so that a model changes only the start (`rclpy.init()`), the spinning and the launch. ROS 1 is not kept: noetic is
   end of life, nobody can test it, and two code paths of untested code is twice the risk. The topic names corrected
   (`SimulationTime`, `Wrench`), the time stamps by the simulation time, the intervals in seconds.
   - The node is a member (`self.node`), not a base class: the user class derives from `ROSInterface` as now.
   - `SpinOnce()` (one `rclpy.spin_once(self.node, timeout_sec=0)`) called by the user in the PreStepUserFunction, or
     `AddToSystem(mbs)` that adds a PreStepUserFunction calling the publishers and `SpinOnce` - the second is less code
     in every example.
   - An optional `/clock` publisher with the simulation time, so that ROS nodes run on the simulation time
     (`use_sim_time:=true`); real-time pacing stays the job of the model (`simulationSettings.timeIntegration.realtime`).
   - `rclpy.shutdown()` in `Shutdown()`, called at the end of the model.
   - The import of rclpy at the use of the class, with an `ImportError` that says how to get it (rule 6 of CLAUDE.md:
     optional dependencies fail clearly at the point of use).
2. **The examples** ported: `ROSMassPoint.py`, `ROSTurtle.py` (turtlesim of ROS 2), `ROSMobileManipulator.py`; the
   ROS nodes of `testData/ROS/` as plain rclpy scripts run by `python` (no ROS package needed), the launch file as a
   Python launch file or a short instruction with two terminals. The header of each example says which ROS 2 and how
   to start it.
3. **robotics.md**, section ROS: ROS 2, how to install it (system install, or RoboStack in a conda environment), how
   to run an example, the test status.
4. **Tests** ([ROS2tests.md](ROS2tests.md)): a pytest of the interface against an emulation of rclpy (no installation,
   in every run of pytest); an integration test with a real ROS 2 in a conda environment by RoboStack, run by hand
   before a release (two processes, DDS on localhost).
5. Not proposed: a C++ ROS 2 node in Exudyn (rclcpp would be a heavy dependency, rule 6), ros2_control hardware
   interfaces, Gazebo bridges. A later step could add `sensor_msgs/JointState` publishing for a `Robot` and a
   `trajectory_msgs/JointTrajectory` subscriber, which are what ROS 2 users of a robot model expect.

## 4. Effort and order

1. The emulation of rclpy for the tests and the pytest of the current functions (it fixes what the port must keep) -
   small.
2. The port of rosInterface.py, the corrections, `AddToSystem`, `/clock` - small to medium.
3. RoboStack environment, the three examples ported and run against turtlesim and the control nodes, screenshots -
   medium; needs the network once for the installation (announced) and a person at the screen for turtlesim.
4. robotics.md, revisions.md (a changed interface: ROS 2 instead of ROS 1).

## 5. Decisions for the maintainer

1. ROS 1 dropped (recommended) or kept beside ROS 2 for one release?
2. `AddToSystem(mbs)` (the interface adds its own PreStepUserFunction) or the user calls `SpinOnce` - or both?
3. Which ROS 2 distribution to test with: Jazzy (LTS to 2029, RoboStack available) - or the LTS of 2026?
4. The integration test only by hand before a release, or also in CI (a Linux job in the `ros:jazzy` Docker image) -
   the latter touches `.github/workflows`.
