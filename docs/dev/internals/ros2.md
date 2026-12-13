# The ROS 2 interface

How `exudyn.robotics.rosInterface` and its examples are built and tested. What a user does with it is the section ROS
of the chapter Robotics of the manual (`docs/manual/robotics.md`); the files of `exudyn.robotics` are in
[robotics.md](robotics.md).

## 1. The decisions

1. **ROS 2 only.** The interface is written for rclpy; the earlier ROS 1 version (rospy, 2023, by Martin Sereinig and
   Peter Manzl) is named in the header of `rosInterface.py` and stays in the history of git. ROS 1 noetic reached its
   end of life in May 2025.
2. **The standard topics and messages of ROS 2** (ros2_control, mobile bases, sensors), each with an optional
   namespace, so that the same nodes talk to the simulated robot and to a real one.
3. **Three cases**: A, a robot in Exudyn - joints, tool pose and gripper published and commanded, a raytraced camera
   as `sensor_msgs/Image`, a laser scanner as `LaserScan`; B, Exudyn as planner or digital twin commanding a robot
   reached by ROS 2; C, a real robot with the same interface - possible, as the nodes use only standard topics, but
   not tested. Each for a simple case (differential drive) and an advanced one (mobile manipulator).
4. **Running**: `AddToSystem(mbs)`, and `SpinOnce(mbs, t)` for a model with a PreStepUserFunction of its own; the
   stamps from the simulation time, `/clock` optional; rclpy imported at the first use, with an ImportError that says
   how to get it; `Shutdown()`.
5. **No C++ node**: rclcpp would be a heavy dependency (CLAUDE.md rule 6).

## 2. Inside

`ROSInterface(nodeName, namespace, publishClock, clockPeriod, qosDepth)` is one node with a `SingleThreadedExecutor`;
`SpinOnce` runs the pending callbacks (`spin_once(timeout_sec=0)` until none is left), writes the commanded robots and
publishes what is due at the simulation time. All topics are `ROSTopic`s with a period; generic ones by `AddPublisher`
and `AddSubscriber`.

- **Case A**: `AddJointStatePublisher`, `AddPosePublisher` (with `/tf`), `AddJointTrajectorySubscriber`,
  `AddJointCommandSubscriber`, `AddToolPoseSubscriber` (by `InverseKinematicsNumerical` of the kinematic chain),
  `AddMobileBase` (`cmd_vel` in, `odom` and `/tf` out, a differential or holonomic base of the joints x, y, heading,
  wheels turning, a stop after a timeout), `AddLaserScanPublisher` (`ShortestDistanceAlongLine` of the general
  contact), `AddCameraPublisher` (a view of the renderer without a window, camera-centric at a marker, raytraced,
  `rgb8`).
- **Case B**: `AddJointTrajectoryPublisher` (`Send`, `SendTrajectory` of a `motion.Trajectory`),
  `AddJointStateSubscriber` (with `robot`, a digital twin), `AddVelocityPublisher`, `AddOdometrySubscriber`.
- **The robot**: a `Robot` created by `CreateKinematicTree` with `PDcontrol` at each link. The commands of all
  subscriptions of a robot are collected in one model of it (`_RobotModel`) and written as `jointPositionOffsetVector`
  and `jointVelocityOffsetVector`; a trajectory starts at the stamp of its header, linear between its points or cubic
  with velocities. The joint names are given once per robot.

The examples (python/Examples/robotics/ROS2*.py, the control nodes as plain rclpy scripts in
python/Examples/testData/ROS2) each run alone without windows, with a second node in the same process, and in two
terminals with ROS 2.

## 3. The tests

| level | what it tests | needs | where it runs |
|---|---|---|---|
| A. an emulation of rclpy | the interface: topics, message contents, intervals, stamps, callbacks, `SpinOnce`, the commanded robots, the scan and the camera | nothing | `python/testing/test_rosInterface.py`, every pytest |
| B. the message definitions of ROS 2 | the field names and types of the emulated messages, against those of Jazzy and Lyrical | `rosbags` (PyPI, pure Python) in the dev environment | the same pytest, skipped without rosbags |
| C. real ROS 2 | DDS between processes, rclpy's type checks, `/clock` and `use_sim_time`, the examples with their nodes | the conda environment venvROS2 by RoboStack | by hand, before a release and after a change of the interface |

### Level A: rclpyEmulation.py

`python/testing/rclpyEmulation.py` is a small rclpy: `init`, `ok`, `shutdown`, `create_node`, `spin_once`, a `Node`
with publishers and subscriptions, a `SingleThreadedExecutor`, and one in-process bus that keeps every published
message per topic. Its messages are those the interface and the example nodes use (builtin_interfaces, std_msgs,
geometry_msgs, sensor_msgs, nav_msgs, trajectory_msgs, tf2_msgs, rosgraph_msgs), with the field types of ROS 2: a
float field takes a float only, a sequence a list or `array.array`, as rclpy checks them. `Install()` puts the modules
into `sys.modules` and returns the bus; `Uninstall()` removes them.

### Level B: rosbags

`rosbags` holds the message definitions of the ROS 2 distributions as typestores. The test compares each emulated
message, field by field with its type, with `Stores.ROS2_LYRICAL` and `Stores.ROS2_JAZZY`.

### Level C: ROS 2 by RoboStack

Every installation needs the network and is announced first. RoboStack builds ROS 2 for conda-forge, so ROS 2 lives in
one conda environment, without a system installation, also on Windows. ROS 2 Lyrical Luth is built for Python 3.14:

```
conda create -n venvROS2 --override-channels -c robostack-lyrical -c conda-forge python=3.14 ros-lyrical-ros-base ros-lyrical-turtlesim ros-lyrical-sensor-msgs ros-lyrical-nav-msgs ros-lyrical-trajectory-msgs ros-lyrical-tf2-msgs ros-lyrical-rosgraph-msgs numpy pip
```

Exudyn from the repository into it, by its Python (exudev sets up the compiler; a plain `pip wheel` in this
environment fails at linking, LNK1181 gdi32.lib):

```
%USERPROFILE%\Anaconda\envs\venvROS2\python.exe tools/exudev --no-conda build
%USERPROFILE%\Anaconda\envs\venvROS2\python.exe -m pip install --no-deps --force-reinstall --no-index dist/exudyn-<version>-cp314-cp314-win_amd64.whl
```

The commands of ROS 2 run in the activated environment (`conda activate venvROS2`) or by
`conda run --no-capture-output -n venvROS2 ...`; in Git Bash with `MSYS_NO_PATHCONV=1`, else a topic `/odom` becomes a
path. In every terminal `set ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so that DDS stays on the computer.

**The manual test**, in python/Examples, two terminals each:

| first terminal | second terminal | expected |
|---|---|---|
| `python robotics/ROS2DifferentialDrive.py -noautopilot -realtime -endTime 25` | `python testData/ROS2/ROS2ControlDifferentialDrive.py` | the robot drives through the room without touching an obstacle; `ros2 topic list` shows /clock /cmd_vel /joint_states /odom /scan /tf; `ros2 topic hz /scan` 10 Hz |
| `python robotics/ROS2MobileManipulator.py -noautopilot -realtime -endTime 16` | `python testData/ROS2/ROS2ControlMobileManipulator.py` (started first) | the node logs the received joint states, tool pose, scan and image of 320x240 every 2 s of simulation time; at the end the tool is at about (2.25, 1.21, 0.61) |
| `python robotics/ROS2CommandRobot.py -robot -endTime 20` | `python robotics/ROS2CommandRobot.py -planner -endTime 15` | the planner sends its trajectory once the joint states arrive; the twin ends upright, the deviation of the robot from the plan is a few hundredths of a radian (the two processes start at different times) |

Each example also runs alone, without windows, with a second node in the same process; it gives the same result with
rclpy as with the emulation.

## 4. Not done

A C++ node, ros2_control hardware interfaces, Gazebo bridges, launch files; ROS 2 in Docker for a CI job (it touches
.github/workflows, the maintainer's decision); a real robot (case C) is not tested.
