# Testing the ROS 2 interface without a full ROS installation

A design note, 2026-12-03, for revision1.15 step RG11.15 (#2511), with [ROS2transition.md](ROS2transition.md): what to
install, or not, to test `exudyn.robotics.rosInterface` on ROS 2 and the ROS examples. The versions are those known on
2026-12-03 - check them before installing; every installation needs the network and is announced first.

## 1. The levels

| level | what it tests | needs | where it runs |
|---|---|---|---|
| A. an emulation of rclpy | the interface: topics, message contents, intervals, time stamps, callbacks, `SpinOnce` | nothing (a Python file in python/testing) | every pytest, every machine and Python version |
| B. real message types without ROS | the field names and types of the messages the interface fills | `pip install rosbags` (pure Python) in a dev env | pytest, skipped without it |
| C. real ROS 2 in a conda environment | publishing and subscribing between processes by DDS, turtlesim, the examples | RoboStack: ROS 2 from conda-forge, no system installation | by hand before a release, Windows or Linux |
| D. real ROS 2 in Docker | as C, on Linux in CI | the `ros:jazzy` image | a CI job (touches .github/workflows: maintainer) |

A and B are what makes the interface testable at all; C proves it against ROS itself.

## 2. Level A: an emulation of rclpy

There is no pip package that emulates rclpy without ROS: `rclpy` is built against the ROS client library (rcl, C) and
the middleware, and is not on PyPI. The emulation is small and ours, `python/testing/rclpyEmulation.py` (about 150
lines), installed into `sys.modules['rclpy']` (and `rclpy.node`, `rclpy.qos`) by the test before it imports
`exudyn.robotics.rosInterface`:

- `init()`, `shutdown()`, `ok()`, `create_node(name)`, `spin_once(node, timeout_sec)`;
- `Node`: `create_publisher(type, topic, qos)`, `create_subscription(type, topic, callback, qos)`, `get_clock().now()`
  (a settable time), `declare_parameter`, `get_parameter`, `get_logger()`;
- one in-process bus: a publish appends the message to the topic, `spin_once` delivers the pending messages to the
  subscribers of that topic; the test reads the published messages of a topic and injects messages as another node
  would.

The message types for level A: minimal dataclasses with the fields the interface uses (`Twist.linear.x`, `PoseStamped.
header.stamp`, `pose.position`, `pose.orientation`, `WrenchStamped`, `Float64MultiArray.data`, `String.data`,
`builtin_interfaces/Time`), in the same file, installed as `geometry_msgs.msg`, `std_msgs.msg`, `builtin_interfaces.msg`.

The tests (`python/testing/test_rosInterface.py`, a pytest as the interface is not a user example): a mass point
moved by a Twist command received on the topic of the example, its pose published at the send interval with the
simulation time as stamp; the system state vector; the topic names; the error message when rclpy is missing (without
the emulation installed).

## 3. Level B: the message definitions of ROS 2 by rosbags

`rosbags` (PyPI, Apache 2.0, pure Python; reads and writes ROS 1 and ROS 2 bag files) contains the message definitions
of the ROS 2 distributions as typestores and builds their Python classes without ROS:

```python
from rosbags.typesys import Stores, get_typestore
typestore = get_typestore(Stores.ROS2_JAZZY)
Twist = typestore.types['geometry_msgs/msg/Twist']
```

The emulation of level A can take its message classes from there when rosbags is installed (`pytest.importorskip`),
so that a misspelled field fails as with ROS. Its classes are frozen dataclasses with all fields as arguments, while
rclpy's messages are mutable with defaults - the emulation wraps them (a factory filling the defaults) or uses them only
to check the field names. A dev-only dependency, in the dev environments, not in the requirements of Exudyn.

Not suitable: `roslibpy` (needs a running rosbridge server, so a ROS installation), Zenoh or a DDS library alone
(`cyclonedds` on PyPI talks DDS but not the ROS 2 type names and topics without the generated types; possible, but
more work than level C for less).

## 4. Level C: ROS 2 in a conda environment by RoboStack

RoboStack (robostack.github.io) builds ROS 2 for conda-forge on Linux, Windows and macOS, so a full ROS 2 lives in one
conda environment without a system installation and without administrator rights. For Jazzy (check the channel name
and the Python version on the RoboStack page before installing; Jazzy is built for Python 3.12):

```
conda create -n venvROS2 -c conda-forge -c robostack-jazzy python=3.12 ros-jazzy-ros-base ros-jazzy-turtlesim ros-jazzy-geometry-msgs ros-jazzy-std-msgs
conda activate venvROS2
python tools/exudev --no-conda build          #Exudyn into this environment (its Python), from the repository
```

then, in two terminals of that environment:

```
set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   #Windows; export ... on Linux: DDS stays on this machine
ros2 run turtlesim turtlesim_node --ros-args -r /turtle1/cmd_vel:=/exudyn/Twist
python python/Examples/robotics/ROSTurtle.py
```

A test script `python/testing/rosIntegrationTest.py` (not a test model: it needs the environment) starts a control
node and a model as two processes with `subprocess`, lets them exchange 2 s of commands and poses, and compares the
final pose with a run of the model where the commands are applied directly. Run by hand before a release, and after a
change of the interface; its result goes into the log.

Disk: about 1-2 GB for ros-base with turtlesim. Windows: the firewall may ask once for the DDS ports when
`ROS_AUTOMATIC_DISCOVERY_RANGE` is not set to LOCALHOST. The environment is named `venvROS2`, outside the version
matrix (WORKFLOW.md section 1, docs/howTo/condaEnvironments.md get a line).

## 5. Level D: Docker in CI (optional)

The official `ros:jazzy` image (Ubuntu 24.04, Python 3.12) with `pip install exudyn` (or the wheel of the build) runs
the integration script of level C in a Linux job. Only if the maintainer wants ROS in CI; it touches .github/workflows.

## 6. Recommendation

Level A in the step that ports the interface (it costs nothing to run and keeps the interface working), B when rosbags
is in the dev environments anyway, C once per release by hand on this machine (RoboStack, Jazzy), D not now.
