# Testing the ROS 2 interface

A design note of revision1.15 step RG11.15 (#2511), with [ROS2transition.md](ROS2transition.md): how
`exudyn.robotics.rosInterface` and the ROS 2 examples are tested, at three levels, and how to set up the environment of
the manual test. Every installation needs the network and is announced first.

## 1. The levels

| level | what it tests | needs | where it runs |
|---|---|---|---|
| A. an emulation of rclpy | the interface: topics, message contents, intervals, stamps, callbacks, `SpinOnce`, the commanded robots, the scan and the camera | nothing | `python/testing/test_rosInterface.py`, every pytest |
| B. the message definitions of ROS 2 | the field names and types of the emulated messages, against those of Jazzy and Lyrical | `rosbags` (PyPI, pure Python) in the dev environment | the same pytest, skipped without rosbags |
| C. real ROS 2 | DDS between processes, rclpy's type checks, `/clock` and `use_sim_time`, the examples with their nodes | the conda environment venvROS2 by RoboStack | by hand, before a release and after a change of the interface |

## 2. Level A: rclpyEmulation.py

`python/testing/rclpyEmulation.py` is a small rclpy: `init`, `ok`, `shutdown`, `create_node`, `spin_once`, a `Node`
with publishers and subscriptions, a `SingleThreadedExecutor`, and one in-process bus that keeps every published
message per topic. Its messages are those the interface and the example nodes use (builtin_interfaces, std_msgs,
geometry_msgs, sensor_msgs, nav_msgs, trajectory_msgs, tf2_msgs, rosgraph_msgs), with the field types of ROS 2: a
float field takes a float only, a sequence a list or `array.array`, as rclpy checks them. `Install()` puts the modules
into `sys.modules` and returns the bus; `Uninstall()` removes them.

## 3. Level B: rosbags

`rosbags` holds the message definitions of the ROS 2 distributions as typestores. The test compares each emulated
message, field by field with its type, with `Stores.ROS2_LYRICAL` and `Stores.ROS2_JAZZY`.

## 4. Level C: ROS 2 by RoboStack

RoboStack builds ROS 2 for conda-forge, so ROS 2 lives in one conda environment, without a system installation, also
on Windows. ROS 2 Lyrical Luth is built for Python 3.14:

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

## 5. Not done

ROS 2 in Docker for a CI job - it touches .github/workflows, the maintainer's decision. A real robot (case C of
ROS2transition.md) is not tested.
