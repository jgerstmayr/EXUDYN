#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN python utility library for robotics
#
# Details:  The interface between Exudyn and ROS 2, by rclpy: one ROS 2 node per ROSInterface, with publishers and
#           subscriptions on the standard topics of ROS 2 - joint states, joint trajectories, the pose of a tool, cmd_vel
#           and odometry of a mobile base, a laser scan by the general contact, a camera image by the raytracer, tf and
#           the clock. Three cases share these topics: a robot simulated in Exudyn, published and commanded by ROS 2 (A);
#           Exudyn as planner or digital twin, commanding a robot reached by ROS 2 (B); a real robot in place of the
#           simulated one, with the same topics (C). The messages are stamped with the simulation time. rclpy is not on
#           PyPI: it comes with an installation of ROS 2, on the system or in a conda environment by RoboStack, see the
#           section ROS of the robotics manual.
#           An earlier version of this module, for ROS 1 by rospy, was written by Martin Sereinig and Peter Manzl (2023).
#
# Author:   Martin Sereinig, Peter Manzl (Original implementation for ROS 1), Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Modified by Anthropic Claude Code
# Date:     2026-12-05
#
# Copyright:This file is part of Exudyn. Exudyn is free software. You can redistribute it and/or modify it under the terms of the Exudyn license. See 'LICENSE.txt' for more details.
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import array
import importlib
import math
import numpy as np
import exudyn
import exudyn.cMath as cMath #the math functions of the C++ code, the same bits on every platform
from exudyn.rigidBodyUtilities import RotationMatrix2EulerParameters, EulerParameters2RotationMatrix, RotationMatrix2RotationVector

#public API of this module; kept complete by tools/checkAll.py (#2444)
__all__ = [
    'standardTopics', 'TimeToStamp', 'StampToTime', 'ROSTopic', 'JointTrajectoryCommand',
    'VelocityCommand', 'JointStateReceiver', 'OdometryReceiver', 'ROSInterface',
    ]

#the standard topics of ROS 2, relative names: they go into the namespace of the node
standardTopics = {
    'jointStates': 'joint_states',
    'jointTrajectory': 'joint_trajectory_controller/joint_trajectory',
    'cmdVel': 'cmd_vel',
    'odom': 'odom',
    'scan': 'scan',
    'image': 'camera/image_raw',
    'tf': 'tf',
    'clock': '/clock',
    }


def _ImportRclpy():
    """rclpy and its executors, or an ImportError that says how to get them"""
    try:
        rclpy = importlib.import_module('rclpy')
        importlib.import_module('rclpy.executors')
    except ImportError as error:
        raise ImportError('exudyn.robotics.rosInterface needs rclpy, the Python client library of ROS 2; it is not on PyPI, '
                          'but comes with ROS 2: install ROS 2 on the system and source its setup script, or create a conda '
                          'environment with ROS 2 by RoboStack (e.g. conda create -n venvROS2 -c robostack-lyrical -c conda-forge '
                          'ros-lyrical-ros-base) and install exudyn into it; see the section ROS of the robotics manual') from error
    return rclpy


def _Message(typeName):
    """the message class of typeName, e.g. 'sensor_msgs/JointState', imported at its first use"""
    (package, name) = typeName.split('/')
    try:
        return getattr(importlib.import_module(package + '.msg'), name)
    except ImportError as error:
        raise ImportError('exudyn.robotics.rosInterface: the ROS 2 message package ' + package + ' is not installed (ros-<distro>-'
                          + package.replace('_', '-') + ')') from error


def TimeToStamp(t):
    """the simulation time t in seconds as builtin_interfaces/Time, the stamp of a header

    Args:
        t: the time in seconds, >= 0

    Returns:
        a builtin_interfaces.msg.Time
    """
    nanoseconds = int(round(float(t)*1e9))
    return _Message('builtin_interfaces/Time')(sec=nanoseconds//1000000000, nanosec=nanoseconds % 1000000000)


def StampToTime(stamp):
    """the time in seconds of a builtin_interfaces/Time or Duration"""
    return stamp.sec + 1e-9*stamp.nanosec


def _Duration(t):
    """t in seconds as builtin_interfaces/Duration"""
    nanoseconds = int(round(float(t)*1e9))
    return _Message('builtin_interfaces/Duration')(sec=nanoseconds//1000000000, nanosec=nanoseconds % 1000000000)


def _Floats(values):
    """a list of Python floats, as the float sequences of rclpy messages take them"""
    return [float(v) for v in values]


def _Quaternion(A):
    """geometry_msgs/Quaternion of the rotation matrix A"""
    ep = RotationMatrix2EulerParameters(np.array(A).reshape((3, 3)))
    return _Message('geometry_msgs/Quaternion')(x=float(ep[1]), y=float(ep[2]), z=float(ep[3]), w=float(ep[0]))


def _RotationMatrix(q):
    """the rotation matrix of a geometry_msgs/Quaternion"""
    return np.array(EulerParameters2RotationMatrix([q.w, q.x, q.y, q.z]))


def _MarkerFrame(mbs, marker, localHT=None):
    """position and rotation matrix of a rigid marker, and of a frame localHT relative to it"""
    p = np.array(mbs.GetMarkerOutput(marker, exudyn.OutputVariableType.Position))
    A = np.array(mbs.GetMarkerOutput(marker, exudyn.OutputVariableType.RotationMatrix)).reshape((3, 3))
    if localHT is not None:
        H = np.array(localHT)
        p = p + A @ H[0:3, 3]
        A = A @ H[0:3, 0:3]
    return (p, A)


def _EvaluateSegment(times, positions, velocities, t):
    """position and velocity at t of a joint trajectory through positions at times: linear without velocities, else cubic
    (Hermite); the first position before times[0], the last one after times[-1]"""
    if t <= times[0]:
        return (positions[0], 0.)
    if t >= times[-1]:
        return (positions[-1], 0.)
    k = int(np.searchsorted(times, t, side='right')) - 1
    dt = times[k+1] - times[k]
    s = (t - times[k])/dt
    (p0, p1) = (positions[k], positions[k+1])
    if velocities is None:
        return (p0 + s*(p1 - p0), (p1 - p0)/dt)
    (v0, v1) = (velocities[k], velocities[k+1])
    p = (2*s**3 - 3*s**2 + 1)*p0 + (s**3 - 2*s**2 + s)*dt*v0 + (-2*s**3 + 3*s**2)*p1 + (s**3 - s**2)*dt*v1
    v = ((6*s**2 - 6*s)*p0 + (-6*s**2 + 6*s)*p1)/dt + (3*s**2 - 4*s + 1)*v0 + (3*s**2 - 2*s)*v1
    return (p, v)


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ROSTopic:
    """a publisher or a subscription of a ROSInterface, as its Add... functions return it; the last message published or
    received is message, at the simulation time time, and count counts them"""
    def __init__(self, interface, messageType, topic, isPublisher, period=None, function=None, callback=None):
        self.interface = interface
        self.messageType = messageType
        self.period = period        #the interval of the periodic publishing, in simulation time
        self.function = function    #function(mbs, t) giving the message to publish, or None
        self.callback = callback    #function(message), called by a subscription at each message
        self.message = None
        self.time = None
        self.count = 0
        self.nextTime = 0.
        self.publisher = None
        self.subscription = None
        if isPublisher:
            self.publisher = interface.node.create_publisher(messageType, topic, interface.qosDepth)
            self.topic = getattr(self.publisher, 'topic_name', topic)
        else:
            self.subscription = interface.node.create_subscription(messageType, topic, self._Receive, interface.qosDepth)
            self.topic = getattr(self.subscription, 'topic_name', topic)

    def _Receive(self, message):
        self.message = message
        self.time = self.interface.time
        self.count += 1
        self.interface.callbackCount += 1
        if self.callback is not None:
            self.callback(message)

    def Publish(self, message):
        """publish message on the topic now"""
        self.publisher.publish(message)
        self.message = message
        self.time = self.interface.time
        self.count += 1

    def _Update(self, mbs, t):
        """publish if the period has passed"""
        if self.function is None or self.period is None or t < self.nextTime - 1e-10:
            return
        message = self.function(mbs, t)
        if message is not None:
            self.Publish(message)
        self.nextTime = max(self.nextTime + self.period, t) if self.period > 0 else t


class JointTrajectoryCommand(ROSTopic):
    """a publisher of trajectory_msgs/JointTrajectory, as AddJointTrajectoryPublisher returns it"""
    jointNames = []

    def Send(self, times, positions, velocities=None, startTime=None):
        """send a joint trajectory: the joints of jointNames move through positions[i] at times[i] after its start

        Args:
            times: the times of the points after the start, in seconds, increasing and > 0
            positions: per point the positions of the joints, a list of lists or a 2D array
            velocities: None, or per point the velocities of the joints; the receiver interpolates cubically with them
            startTime: None to start when it is received, else the start in the time of the receiver (with the clock of
                ROSInterface, the simulation time)
        """
        JointTrajectory = _Message('trajectory_msgs/JointTrajectory')
        Point = _Message('trajectory_msgs/JointTrajectoryPoint')
        message = JointTrajectory()
        if startTime is not None:
            message.header.stamp = TimeToStamp(startTime)
        message.joint_names = list(self.jointNames)
        points = []
        for (i, t) in enumerate(times):
            point = Point(positions=_Floats(positions[i]), time_from_start=_Duration(t))
            if velocities is not None:
                point.velocities = _Floats(velocities[i])
            points.append(point)
        message.points = points
        self.Publish(message)

    def SendTrajectory(self, trajectory, sampleTime=0.1):
        """send an exudyn.robotics.motion.Trajectory, sampled with its velocities every sampleTime seconds

        Args:
            trajectory: the Trajectory (or an object with Evaluate(t) returning [q, q_t, q_tt] and GetTimes())
            sampleTime: the interval of the points
        """
        tEnd = float(trajectory.GetTimes()[-1])
        times = [float(t) for t in np.arange(sampleTime, tEnd - 0.5*sampleTime, sampleTime)] + [tEnd]
        values = [trajectory.Evaluate(t) for t in times]
        self.Send(times, [v[0] for v in values], [v[1] for v in values])


class VelocityCommand(ROSTopic):
    """a publisher of geometry_msgs/Twist on cmd_vel, as AddVelocityPublisher returns it"""
    def Send(self, forward, turnRate, sideways=0.):
        """send the velocity of a mobile base, in the frame of the base

        Args:
            forward: the velocity along x, in m/s
            turnRate: the angular velocity about z, in rad/s
            sideways: the velocity along y, of a holonomic base, in m/s
        """
        message = _Message('geometry_msgs/Twist')()
        message.linear.x = float(forward)
        message.linear.y = float(sideways)
        message.angular.z = float(turnRate)
        self.Publish(message)


class JointStateReceiver(ROSTopic):
    """a subscription of sensor_msgs/JointState, as AddJointStateSubscriber returns it"""
    jointNames = None

    def Positions(self, jointNames=None):
        """the last received positions of jointNames (default: those of AddJointStateSubscriber, else all received), a
        numpy array; None before the first message"""
        return self._Values('position', jointNames)

    def Velocities(self, jointNames=None):
        """the last received velocities, as Positions"""
        return self._Values('velocity', jointNames)

    def _Values(self, field, jointNames):
        if self.message is None:
            return None
        names = list(self.message.name)
        values = list(getattr(self.message, field))
        jointNames = jointNames if jointNames is not None else (self.jointNames if self.jointNames is not None else names)
        return np.array([values[names.index(name)] for name in jointNames])


class OdometryReceiver(ROSTopic):
    """a subscription of nav_msgs/Odometry, as AddOdometrySubscriber returns it"""
    def Pose(self):
        """the last received planar pose [x, y, heading], a numpy array; None before the first message"""
        if self.message is None:
            return None
        pose = self.message.pose.pose
        A = _RotationMatrix(pose.orientation)
        return np.array([pose.position.x, pose.position.y, cMath.atan2(A[1, 0], A[0, 0])])

    def Velocity(self):
        """the last received velocity [forward, sideways, turn rate] in the frame of the base; None before the first message"""
        if self.message is None:
            return None
        twist = self.message.twist.twist
        return np.array([twist.linear.x, twist.linear.y, twist.angular.z])


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class _RobotModel:
    """the model of a Robot created by CreateKinematicTree, its joint names and its commanded joint coordinates: the
    commands of all subscriptions of a robot are collected here and written as the offsets of its PD control; with
    gravity compensation, jointForceVector is the joint forces of the model plus the static torques at the commanded
    coordinates"""
    def __init__(self, robot, jointNames):
        data = getattr(robot, 'modelData', None)
        if data is None or data['modelType'] != 'kinematicTree':
            raise ValueError('ROSInterface: create the model of the robot by robot.CreateKinematicTree(mbs) first')
        self.robot = robot
        self.mbs = data['mbs']
        self.oKT = data['objectKinematicTree']
        creator = data.get('userItemCreator')
        self.Set = self.mbs.SetObjectParameter if creator is None else creator.SetKinematicTreeParameter
        self.Get = self.mbs.GetObjectParameter if creator is None else creator.GetKinematicTreeParameter
        n = robot.NumberOfLinks()
        self.jointNames = ['joint' + str(i+1) for i in range(n)]
        self.namesGiven = False
        if jointNames is not None:
            self.SetJointNames(jointNames)
        q0 = np.array(robot.q0, dtype=float)
        self.q = q0.copy() if len(q0) == n else np.zeros(n)
        self.q_t = np.zeros(n)
        self.segments = {}       #joint index -> (times, positions, velocities or None) of the commanded motion
        self.commanded = False   #True once a subscription commands the robot: then the offsets are written in each step
        self.base = None         #the mobile base of AddMobileBase
        self.lastTime = None
        self.gravityCompensation = None #True or False, as the functions that command the robot give it
        self.chain = None        #the KinematicChain of the robot, for its static torques
        self.qCompensated = None #the commanded coordinates of the last compensation
        self.compensation = None #the joint torques that hold the robot against gravity at qCompensated
        self.modelForce = None   #the joint forces of the model, to which the compensation is added
        self.writtenForce = None #jointForceVector as last written here

    def SetJointNames(self, jointNames):
        """the names of the joints, one per link"""
        if len(jointNames) != len(self.jointNames):
            raise ValueError('ROSInterface: the robot has ' + str(len(self.jointNames)) + ' joints, but ' + str(len(jointNames))
                             + ' joint names are given')
        self.jointNames = list(jointNames)
        self.namesGiven = True

    def Indices(self, jointNames):
        """the indices of jointNames"""
        unknown = [name for name in jointNames if name not in self.jointNames]
        if unknown:
            raise ValueError('ROSInterface: unknown joint names ' + str(unknown) + '; the robot has ' + str(self.jointNames))
        return [self.jointNames.index(name) for name in jointNames]

    def StartCommands(self, gravityCompensation):
        """from now on, the offsets of the PD control are written in each step, with gravityCompensation also the
        compensation of gravity at the commanded coordinates"""
        n = len(self.jointNames)
        if len(self.Get(self.oKT, 'jointPControlVector')) != n:
            raise ValueError('ROSInterface: the commands of a robot act by the PD control of its joints; give each RobotLink PDcontrol')
        if self.gravityCompensation is not None and self.gravityCompensation != bool(gravityCompensation):
            raise ValueError('ROSInterface: the robot has gravityCompensation=' + str(self.gravityCompensation) + ' already; give '
                             'the same value to all functions that command it')
        self.gravityCompensation = bool(gravityCompensation)
        if self.gravityCompensation and self.chain is None:
            if self.robot.modelData.get('objectBase') is not None:
                raise ValueError('ROSInterface: gravityCompensation holds a robot whose base is fixed at base.HT; give '
                                 'gravityCompensation=False for a robot on a floating base')
            self.chain = self.robot.GetKinematicChain()
            self.CompensateGravity() #from the start, so that the initial accelerations of the solver see it
        self.commanded = True

    def CompensateGravity(self):
        """jointForceVector = the joint forces of the model + the joint torques that hold the robot against gravity at the
        commanded coordinates q, as the controller of a real robot adds them; the joint forces of the model are what
        jointForceVector holds when it differs from what was written here, i.e. what the model wrote; written only when
        the compensation or the forces of the model change"""
        changed = False
        force = self.Get(self.oKT, 'jointForceVector')
        if self.writtenForce is None or not np.array_equal(force, self.writtenForce):
            self.modelForce = np.array(force, dtype=float) if len(force) != 0 else np.zeros(len(self.q))
            changed = True
        if self.qCompensated is None or not np.array_equal(self.q, self.qCompensated):
            compensation = -self.chain.StaticTorques(self.q)
            if self.qCompensated is None:
                self.qCompensated = self.q.copy()
            else:
                np.copyto(self.qCompensated, self.q)
            if self.compensation is None or not np.array_equal(compensation, self.compensation):
                self.compensation = compensation
                changed = True
        if changed:
            self.writtenForce = self.modelForce + self.compensation
            self.Set(self.oKT, 'jointForceVector', self.writtenForce)

    def JointCoordinates(self):
        """the joint coordinates, velocities and the forces of the PD control and jointForceVector, of the current state"""
        OVT = exudyn.OutputVariableType
        q = np.array(self.mbs.GetObjectOutputBody(self.oKT, OVT.Coordinates))
        q_t = np.array(self.mbs.GetObjectOutputBody(self.oKT, OVT.Coordinates_t))
        effort = np.zeros(len(q))
        for (gain, offset, value) in [('jointPControlVector', 'jointPositionOffsetVector', q), ('jointDControlVector', 'jointVelocityOffsetVector', q_t)]:
            P = np.array(self.Get(self.oKT, gain))
            if len(P) != 0:
                effort += P*(np.array(self.Get(self.oKT, offset)) - value)
        force = np.array(self.Get(self.oKT, 'jointForceVector'))
        if len(force) != 0:
            effort += force
        return (q, q_t, effort)

    def SetMotion(self, indices, times, positions, velocities=None):
        """the commanded joints indices move from their current command, at times[0], through positions[k] at times[k+1]"""
        for (j, i) in enumerate(indices):
            P = [self.q[i]] + [p[j] for p in positions]
            V = None if velocities is None else [self.q_t[i]] + [v[j] for v in velocities]
            self.segments[i] = (np.array(times, dtype=float), np.array(P, dtype=float), None if V is None else np.array(V, dtype=float))

    def SetCoordinates(self, indices, q, q_t=None):
        """the commanded joints indices are set to q (and q_t)"""
        for (j, i) in enumerate(indices):
            self.segments.pop(i, None)
            self.q[i] = q[j]
            self.q_t[i] = 0. if q_t is None else q_t[j]

    def Write(self, t):
        """the commanded coordinates at time t, as offsets of the PD control"""
        h = 0. if self.lastTime is None else t - self.lastTime
        self.lastTime = t
        for (i, (times, positions, velocities)) in list(self.segments.items()):
            (self.q[i], self.q_t[i]) = _EvaluateSegment(times, positions, velocities, t)
            if t >= times[-1]:
                del self.segments[i]
        if self.base is not None:
            self.base.Integrate(self, t, h)
        self.Set(self.oKT, 'jointPositionOffsetVector', self.q.tolist())
        self.Set(self.oKT, 'jointVelocityOffsetVector', self.q_t.tolist())
        if self.gravityCompensation:
            self.CompensateGravity()


class _MobileBase:
    """the planar motion of a mobile base by the joints x, y and heading of a robot, commanded by cmd_vel: the commanded
    pose is the integral of the commanded velocity, the wheels turn as those of a differential drive"""
    def __init__(self, poseJoints, wheelJoints, wheelRadius, track, holonomic, timeout):
        self.poseJoints = poseJoints
        self.wheelJoints = wheelJoints
        self.wheelRadius = wheelRadius
        self.track = track
        self.holonomic = holonomic
        self.timeout = timeout
        self.velocity = np.zeros(3) #forward, sideways, turn rate
        self.commandTime = None

    def Command(self, message, t):
        self.velocity = np.array([message.linear.x, message.linear.y if self.holonomic else 0., message.angular.z])
        self.commandTime = t

    def Integrate(self, model, t, h):
        if self.commandTime is None or (self.timeout > 0 and t - self.commandTime > self.timeout):
            self.velocity = np.zeros(3) #no command for timeout seconds: the base stops, as the controllers of ROS 2 do
        (ix, iy, iphi) = self.poseJoints
        (v, vSide, omega) = self.velocity
        phi = model.q[iphi]
        (c, s) = (cMath.cos(phi), cMath.sin(phi))
        model.q_t[ix] = c*v - s*vSide
        model.q_t[iy] = s*v + c*vSide
        model.q_t[iphi] = omega
        for i in self.poseJoints:
            model.q[i] += h*model.q_t[i]
        if self.wheelJoints is not None:
            (left, right) = self.wheelJoints
            model.q_t[left] = (v - 0.5*self.track*omega)/self.wheelRadius
            model.q_t[right] = (v + 0.5*self.track*omega)/self.wheelRadius
            model.q[left] += h*model.q_t[left]
            model.q[right] += h*model.q_t[right]


#%%+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class ROSInterface:
    """a ROS 2 node for a simulation in Exudyn, with publishers and subscriptions on the standard topics of ROS 2:

    - a robot in Exudyn (case A): AddJointStatePublisher, AddPosePublisher (the tool), AddJointTrajectorySubscriber,
      AddJointCommandSubscriber (e.g. a gripper), AddToolPoseSubscriber, AddMobileBase (cmd_vel, odom, tf),
      AddLaserScanPublisher, AddCameraPublisher;
    - Exudyn commanding a robot reached by ROS 2 (case B): AddJointTrajectoryPublisher, AddJointStateSubscriber (also
      as the digital twin of the robot), AddVelocityPublisher, AddOdometrySubscriber;
    - any other message: AddPublisher, AddSubscriber.

    AddToSystem(mbs) lets the solver call SpinOnce in each step, which receives the messages, applies the commands to the
    model and publishes at the periods of the publishers; with a PreStepUserFunction of its own, the model calls
    SpinOnce(mbs, t) in it. The messages are stamped with the simulation time; publishClock publishes it on /clock, for
    the nodes with use_sim_time. Topics given by relative names go into the namespace. A real robot (case C) has the
    topics of the simulated one: the commands of case B reach either.

    A robot commanded by the interface follows its commanded joint coordinates by the PD control of its links, and with
    gravityCompensation=True (the default of the functions that command it) the interface adds the joint torques that
    hold it against gravity there, -KinematicChain.StaticTorques of the commanded coordinates with Robot.gravity, as the
    controller of a real robot does: it holds its pose instead of sagging by the static torque over the P gain. They go
    into jointForceVector of the KinematicTree, added to the joint forces of the model: what the model writes into
    jointForceVector, before the simulation or in its PreStepUserFunction before SpinOnce, is kept and the compensation
    added to it; jointForceVector is written only when the compensation or these forces change.

    Example:
        ros = ROSInterface(nodeName='exudyn', namespace='robot1')
        ros.AddJointStatePublisher(robot, jointNames=names, period=0.02)
        ros.AddJointTrajectorySubscriber(robot)
        ros.AddToSystem(mbs)
        mbs.SolveDynamic(simulationSettings)
        ros.Shutdown()
    """
    def __init__(self, nodeName='exudyn', namespace='', publishClock=False, clockPeriod=0.01, qosDepth=10):
        """create the ROS 2 node; rclpy.init() if it was not called before

        Args:
            nodeName: the name of the node
            namespace: the namespace of the node and its relative topics, e.g. 'robot1'; '' for none
            publishClock: True: publish the simulation time on /clock (rosgraph_msgs/Clock), for nodes run with use_sim_time
            clockPeriod: the interval of /clock in simulation time
            qosDepth: the depth of the history of the publishers and subscriptions (reliable, volatile)
        """
        rclpy = _ImportRclpy()
        self.rclpy = rclpy
        self.ownsContext = not rclpy.ok()
        if self.ownsContext:
            rclpy.init()
        self.node = rclpy.create_node(nodeName, namespace=namespace)
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.qosDepth = qosDepth
        self.time = 0.          #the simulation time of the last SpinOnce
        self.callbackCount = 0
        self.maxCallbacksPerSpin = 100
        self.topics = []        #all ROSTopic
        self.robotModels = {}   #id(robot) -> _RobotModel
        self.tfPublisher = None
        self.clockTopic = None
        if publishClock:
            Clock = _Message('rosgraph_msgs/Clock')
            self.clockTopic = self.AddPublisher(Clock, standardTopics['clock'], period=clockPeriod,
                                                function=lambda mbs, t: Clock(clock=TimeToStamp(t)))

    #%%+++ generic publishers and subscriptions
    def AddPublisher(self, messageType, topic, period=None, function=None):
        """a publisher of any message type: published by Publish(message) of the returned ROSTopic, or periodically

        Args:
            messageType: the message class, or its name as 'package/Name', e.g. 'std_msgs/String'
            topic: the topic, relative to the namespace unless it starts with '/'
            period: None, or the interval of publishing in simulation time (0: in each step)
            function: with period, function(mbs, t) returning the message to publish (or None for none)

        Returns:
            the ROSTopic
        """
        if isinstance(messageType, str):
            messageType = _Message(messageType)
        topicObject = ROSTopic(self, messageType, topic, True, period=period, function=function)
        self.topics.append(topicObject)
        return topicObject

    def AddSubscriber(self, messageType, topic, callback=None):
        """a subscription of any message type: the last message is in message of the returned ROSTopic

        Args:
            messageType: the message class, or its name as 'package/Name'
            topic: the topic, relative to the namespace unless it starts with '/'
            callback: None, or callback(message), called in SpinOnce for each received message

        Returns:
            the ROSTopic
        """
        if isinstance(messageType, str):
            messageType = _Message(messageType)
        topicObject = ROSTopic(self, messageType, topic, False, callback=callback)
        self.topics.append(topicObject)
        return topicObject

    def _AddTopic(self, topicClass, messageType, topic, isPublisher):
        topicObject = topicClass(self, _Message(messageType), topic, isPublisher)
        self.topics.append(topicObject)
        return topicObject

    def PublishTransforms(self, transforms, t=None):
        """publish frames on tf (tf2_msgs/TFMessage)

        Args:
            transforms: a list of (parentFrameId, childFrameId, position, rotationMatrix), the child frame in the parent frame
            t: the time of the stamp; None: the time of the last SpinOnce
        """
        if self.tfPublisher is None:
            self.tfPublisher = self.AddPublisher('tf2_msgs/TFMessage', standardTopics['tf'])
        TransformStamped = _Message('geometry_msgs/TransformStamped')
        messages = []
        for (parent, child, p, A) in transforms:
            transform = TransformStamped(child_frame_id=child)
            transform.header.stamp = TimeToStamp(self.time if t is None else t)
            transform.header.frame_id = parent
            (transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z) = _Floats(p)
            transform.transform.rotation = _Quaternion(A)
            messages.append(transform)
        self.tfPublisher.Publish(_Message('tf2_msgs/TFMessage')(transforms=messages))

    #%%+++ a robot in Exudyn (case A)
    def _RobotModel(self, robot, jointNames):
        model = self.robotModels.get(id(robot))
        if model is None:
            model = self.robotModels[id(robot)] = _RobotModel(robot, jointNames)
        elif jointNames is not None and list(jointNames) != model.jointNames:
            if model.namesGiven:
                raise ValueError('ROSInterface: the robot has the joint names ' + str(model.jointNames) + ' already')
            model.SetJointNames(jointNames)
        return model

    def AddJointStatePublisher(self, robot, jointNames=None, topic=standardTopics['jointStates'], period=0.02):
        """publish the joints of a robot as sensor_msgs/JointState: positions, velocities and as effort the joint forces of
        the PD control and of jointForceVector

        Args:
            robot: a Robot whose model was created by CreateKinematicTree
            jointNames: the names of the joints, one per link; None: 'joint1', 'joint2', ... until names are given; the
                names of a robot are given once, before the first function that refers to joints by name
            topic: the topic
            period: the interval in simulation time

        Returns:
            the ROSTopic
        """
        model = self._RobotModel(robot, jointNames)
        JointState = _Message('sensor_msgs/JointState')
        def Function(mbs, t):
            (q, q_t, effort) = model.JointCoordinates()
            message = JointState(name=list(model.jointNames), position=_Floats(q), velocity=_Floats(q_t), effort=_Floats(effort))
            message.header.stamp = TimeToStamp(t)
            return message
        return self.AddPublisher(JointState, topic, period=period, function=Function)

    def AddPosePublisher(self, mbs, marker, topic='tool_pose', frameId='world', childFrameId='tool0', localHT=None, period=0.02,
                         publishTF=True):
        """publish the frame of a rigid marker, e.g. the tool (TCP) of a robot, as geometry_msgs/PoseStamped and on tf

        Args:
            mbs: the MainSystem of the marker
            marker: a rigid marker, e.g. MarkerKinematicTreeRigid at the last link of a robot
            topic: the topic of the pose
            frameId: the frame of the global coordinates of Exudyn in ROS
            childFrameId: the name of the frame of the marker on tf
            localHT: None, or the frame relative to the marker as HT (e.g. the tool of a Robot, robot.tool.HT)
            period: the interval in simulation time
            publishTF: True: also publish the frame on tf

        Returns:
            the ROSTopic
        """
        PoseStamped = _Message('geometry_msgs/PoseStamped')
        def Pose(mbs, t):
            (p, A) = _MarkerFrame(mbs, marker, localHT)
            if publishTF:
                self.PublishTransforms([(frameId, childFrameId, p, A)], t)
            message = PoseStamped()
            message.header.stamp = TimeToStamp(t)
            message.header.frame_id = frameId
            (message.pose.position.x, message.pose.position.y, message.pose.position.z) = _Floats(p)
            message.pose.orientation = _Quaternion(A)
            return message
        return self.AddPublisher(PoseStamped, topic, period=period, function=Pose)

    def AddJointTrajectorySubscriber(self, robot, jointNames=None, topic=standardTopics['jointTrajectory'], gravityCompensation=True):
        """command the joints of a robot by trajectory_msgs/JointTrajectory, as the joint_trajectory_controller of
        ros2_control: a new trajectory replaces the motion of its joints, starting from their commanded coordinates at the
        stamp of its header (or at once, with a zero stamp); between its points the joints move linearly, or cubically
        if the points have velocities; the joints follow by the PD control of the robot, with gravityCompensation held
        against gravity at the commanded coordinates

        Args:
            robot: a Robot whose model was created by CreateKinematicTree, with PDcontrol at each link
            jointNames: the names of the joints, given once per robot
            topic: the topic
            gravityCompensation: True: the robot compensates gravity at its commanded joint coordinates, as the
                controller of a real robot does (see ROSInterface); the same value for all functions that command a robot

        Returns:
            the ROSTopic
        """
        model = self._RobotModel(robot, jointNames)
        model.StartCommands(gravityCompensation)
        def Callback(message):
            if len(message.points) == 0:
                return
            indices = model.Indices(list(message.joint_names))
            tStart = max(self.time, StampToTime(message.header.stamp))
            times = [tStart] + [tStart + StampToTime(point.time_from_start) for point in message.points]
            positions = [list(point.positions) for point in message.points]
            hasVelocities = all(len(point.velocities) == len(indices) for point in message.points)
            velocities = [list(point.velocities) for point in message.points] if hasVelocities else None
            if times[1] <= times[0]: #a first point at the start: it is the start
                model.SetCoordinates(indices, positions[0], None if velocities is None else velocities[0])
                (times, positions) = (times[1:], positions[1:])
                velocities = None if velocities is None else velocities[1:]
                if len(positions) == 0:
                    return
            model.SetMotion(indices, times, positions, velocities)
        return self.AddSubscriber(_Message('trajectory_msgs/JointTrajectory'), topic, callback=Callback)

    def AddJointCommandSubscriber(self, robot, jointNames, topic='forward_position_controller/commands', duration=0.,
                                  gravityCompensation=True):
        """command joints of a robot by std_msgs/Float64MultiArray, as the forward_command_controller of ros2_control,
        e.g. the fingers of a gripper on 'gripper_controller/commands': the values are the positions of jointNames

        Args:
            robot: a Robot whose model was created by CreateKinematicTree, with PDcontrol at each link
            jointNames: the names of the commanded joints, in the order of the values; the robot must have them
            topic: the topic
            duration: 0: the commanded positions jump to the values; > 0: they move there linearly in duration seconds
            gravityCompensation: True: the robot compensates gravity at its commanded joint coordinates, as the
                controller of a real robot does (see ROSInterface); the same value for all functions that command a robot

        Returns:
            the ROSTopic
        """
        model = self._RobotModel(robot, None)
        model.StartCommands(gravityCompensation)
        indices = model.Indices(jointNames)
        def Callback(message):
            values = list(message.data)
            if len(values) != len(indices):
                self.node.get_logger().warning('ROSInterface: ' + topic + ' expects ' + str(len(indices)) + ' values, got ' + str(len(values)))
                return
            if duration > 0:
                model.SetMotion(indices, [self.time, self.time + duration], [values])
            else:
                model.SetCoordinates(indices, values)
        return self.AddSubscriber(_Message('std_msgs/Float64MultiArray'), topic, callback=Callback)

    def AddToolPoseSubscriber(self, robot, topic='target_pose', ikRobot=None, jointIndices=None, duration=2., gravityCompensation=True):
        """command the tool (TCP) of a robot by geometry_msgs/PoseStamped: the joints move linearly in duration seconds to
        the solution of the numerical inverse kinematics nearest to their commanded coordinates; the pose is in the frame
        of the global coordinates of ikRobot (its base frame, if base.HT is the identity)

        Args:
            robot: a Robot whose model was created by CreateKinematicTree, with PDcontrol at each link
            topic: the topic
            ikRobot: None: robot, which must be serial; else a serial Robot for the inverse kinematics, e.g. the arm of a
                mobile manipulator with its base at the mount of the arm, whose joints are jointIndices of robot
            jointIndices: the indices of the joints of ikRobot in robot; None: all
            duration: the time of the motion, in seconds
            gravityCompensation: True: the robot compensates gravity at its commanded joint coordinates, as the
                controller of a real robot does (see ROSInterface); the same value for all functions that command a robot

        Returns:
            the ROSTopic
        """
        model = self._RobotModel(robot, None)
        model.StartCommands(gravityCompensation)
        chain = (robot if ikRobot is None else ikRobot).GetKinematicChain()
        indices = list(range(len(model.jointNames))) if jointIndices is None else list(jointIndices)
        def Callback(message):
            pose = message.pose
            HT = np.eye(4)
            HT[0:3, 0:3] = _RotationMatrix(pose.orientation)
            HT[0:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
            (q, success, iterations) = chain.InverseKinematicsNumerical(HT, model.q[indices], restarts=5)
            if not success:
                self.node.get_logger().warning('ROSInterface: ' + topic + ': the pose cannot be reached')
                return
            model.SetMotion(indices, [self.time, self.time + duration], [list(q)])
        return self.AddSubscriber(_Message('geometry_msgs/PoseStamped'), topic, callback=Callback)

    def AddMobileBase(self, robot, poseJoints=(0, 1, 2), wheelJoints=None, wheelRadius=0.1, track=0.5, holonomic=False,
                      cmdVelTopic=standardTopics['cmdVel'], odomTopic=standardTopics['odom'], odomFrameId='odom',
                      baseFrameId='base_link', period=0.02, publishTF=True, timeout=0.5, gravityCompensation=True):
        """a mobile base by the joints x, y and heading of a robot (prismatic, prismatic, revolute about z, as in a planar
        model of a mobile robot): commanded by geometry_msgs/Twist on cmd_vel - the commanded pose is the integral of the
        commanded velocity, followed by the PD control -, the pose and the velocity of the model published as
        nav_msgs/Odometry on odom and as the frame odom - base_link on tf

        Args:
            robot: a Robot whose model was created by CreateKinematicTree, with PDcontrol at each link
            poseJoints: the indices of the joints x, y and heading
            wheelJoints: None, or the indices of the joints of the left and right wheel of a differential drive, which turn
                with the commanded velocity
            wheelRadius: the radius of the wheels
            track: the distance of the wheels
            holonomic: True: the base also moves sideways, by linear.y of cmd_vel (e.g. on mecanum wheels)
            cmdVelTopic: the topic of the velocity commands
            odomTopic: the topic of the odometry
            odomFrameId: the frame of odometry and tf
            baseFrameId: the frame of the base in odometry and tf
            period: the interval of odometry in simulation time
            publishTF: True: publish the frame of the base on tf
            timeout: the base stops if no command came for timeout seconds; 0: it keeps the last command
            gravityCompensation: True: the robot compensates gravity at its commanded joint coordinates, as the
                controller of a real robot does (see ROSInterface); the same value for all functions that command a robot

        Returns:
            the ROSTopic of the subscription of cmd_vel and the ROSTopic of odometry
        """
        model = self._RobotModel(robot, None)
        model.StartCommands(gravityCompensation)
        model.base = _MobileBase(list(poseJoints), None if wheelJoints is None else list(wheelJoints), wheelRadius, track,
                                 holonomic, timeout)
        cmdVel = self.AddSubscriber(_Message('geometry_msgs/Twist'), cmdVelTopic,
                                    callback=lambda message: model.base.Command(message, self.time))
        Odometry = _Message('nav_msgs/Odometry')
        (ix, iy, iphi) = poseJoints
        def Function(mbs, t):
            (q, q_t, effort) = model.JointCoordinates()
            (c, s) = (cMath.cos(q[iphi]), cMath.sin(q[iphi]))
            A = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
            p = [q[ix], q[iy], 0.]
            message = Odometry(child_frame_id=baseFrameId)
            message.header.stamp = TimeToStamp(t)
            message.header.frame_id = odomFrameId
            (message.pose.pose.position.x, message.pose.pose.position.y) = (float(p[0]), float(p[1]))
            message.pose.pose.orientation = _Quaternion(A)
            message.twist.twist.linear.x = float(c*q_t[ix] + s*q_t[iy])
            message.twist.twist.linear.y = float(-s*q_t[ix] + c*q_t[iy])
            message.twist.twist.angular.z = float(q_t[iphi])
            if publishTF:
                self.PublishTransforms([(odomFrameId, baseFrameId, p, A)], t)
            return message
        odom = self.AddPublisher(Odometry, odomTopic, period=period, function=Function)
        return (cmdVel, odom)

    def AddLaserScanPublisher(self, mbs, generalContactIndex, marker, topic=standardTopics['scan'], frameId='laser',
                              angleMin=-0.75*np.pi, angleMax=0.75*np.pi, numberOfRays=271, rangeMin=0.05, rangeMax=10.,
                              period=0.1, worldFrameId=None):
        """a laser scanner (lidar) at a rigid marker, publishing sensor_msgs/LaserScan: the rays lie in the x-y plane of
        the marker, at angles about its z axis from its x axis, and measure the distance to the geometry of a
        GeneralContact (e.g. of CreateDistanceSensorGeometry) by ShortestDistanceAlongLine; no return within rangeMax is
        inf, as ROS 2 has it

        Args:
            mbs: the MainSystem
            generalContactIndex: the number of the GeneralContact with the geometry
            marker: the rigid marker of the scanner
            topic: the topic
            frameId: the frame of the scan
            angleMin: the angle of the first ray, in radians
            angleMax: the angle of the last ray, in radians
            numberOfRays: the number of rays, > 1
            rangeMin: the smallest range of the scanner, in m
            rangeMax: the largest range of the scanner, in m
            period: the interval in simulation time, also the scan_time of the message
            worldFrameId: None, or the frame of the global coordinates, in which the frame of the scanner is published on tf

        Returns:
            the ROSTopic
        """
        if numberOfRays < 2:
            raise ValueError('ROSInterface.AddLaserScanPublisher: numberOfRays must be > 1')
        LaserScan = _Message('sensor_msgs/LaserScan')
        increment = (angleMax - angleMin)/(numberOfRays - 1)
        directions = [np.array([cMath.cos(angleMin + i*increment), cMath.sin(angleMin + i*increment), 0.]) for i in range(numberOfRays)]
        def Function(mbs, t):
            (p, A) = _MarkerFrame(mbs, marker)
            contact = mbs.GetGeneralContact(generalContactIndex)
            ranges = []
            for direction in directions:
                d = contact.ShortestDistanceAlongLine(pStart=p, direction=A @ direction, minDistance=rangeMin, maxDistance=rangeMax)
                ranges.append(float(d) if d < rangeMax else math.inf)
            message = LaserScan(angle_min=float(angleMin), angle_max=float(angleMax), angle_increment=float(increment),
                                scan_time=float(period), range_min=float(rangeMin), range_max=float(rangeMax), ranges=ranges)
            message.header.stamp = TimeToStamp(t)
            message.header.frame_id = frameId
            if worldFrameId is not None:
                self.PublishTransforms([(worldFrameId, frameId, p, A)], t)
            return message
        return self.AddPublisher(LaserScan, topic, period=period, function=Function)

    def AddCameraPublisher(self, SC, marker, topic=standardTopics['image'], frameId='camera', viewID=1, size=(320, 240),
                           fieldOfView=60., period=0.5, mbsNumber=0, worldFrameId=None, nearDistance=None):
        """a camera at a rigid marker, publishing sensor_msgs/Image (rgb8): the view along the x axis of the marker, with
        its z axis up, rendered by the raytracer without a window, in the view viewID of the renderer, which the camera
        takes over (its window size, camera settings and model view); view 0, the main view, stays as it is; graphics
        around the camera hide the view - also the box of its inertia that mbs.CreateRigidBody draws for a body without
        graphicsDataList -, unless nearDistance leaves them out

        Args:
            SC: the SystemContainer
            marker: the rigid marker of the camera
            topic: the topic
            frameId: the frame of the image
            viewID: the view of the renderer for the camera, 1, 2 or 3
            size: [width, height] of the image in pixels
            fieldOfView: the vertical angle of view, in degrees
            period: the interval in simulation time
            mbsNumber: the number of the MainSystem of the marker in SC
            worldFrameId: None, or the frame of the global coordinates, in which the frame of the camera is published on tf
            nearDistance: None for the automatic near plane, or the distance from the camera within which nothing is
                drawn, such as the graphics of the body that carries the camera; it sets camera.nearFarPlaneOffset, with
                the far plane at 10 times the size of the scene

        Returns:
            the ROSTopic
        """
        if viewID not in [1, 2, 3]:
            raise ValueError('ROSInterface.AddCameraPublisher: viewID must be 1, 2 or 3')
        Image = _Message('sensor_msgs/Image')
        view = getattr(SC.visualizationSettings, 'view' + str(viewID))
        perspective = 0.5
        #the camera-centric view looks along -z of its frame, with y up: turned to look along x, with z up
        rotationVector = RotationMatrix2RotationVector(np.array([[0, 0, -1.], [-1, 0, 0], [0, 1, 0]]).T)
        enabled = [False] #the view enabled at the first image
        def Function(mbs, t):
            if not enabled[0]:
                enabled[0] = True
                view.window.renderWindowSize = list(size)
                view.window.showComputationInfo = False
                view.scene.drawWorldBasis = False
                view.scene.drawCoordinateSystem = 0
                view.camera.modelCentricView = True
                SC.renderer.EnableView(viewID, createWindow=False)
                SC.renderer.ZoomAll(viewID=viewID) #the size of the scene, for the angle of view
                SC.renderer.RedrawAndGetImage(useRaytracer=True, viewID=viewID)
            state = SC.renderer.GetState(viewID=viewID)
            camera = view.camera
            camera.modelCentricView = False
            camera.perspective = perspective
            camera.trackMarker = int(marker)
            camera.trackMarkerMbsNumber = mbsNumber
            camera.trackMarkerOrientation = [1, 1, 1]
            camera.cameraPosition = [0, 0, 0]
            if nearDistance is not None:
                camera.nearFarPlaneOffset = [nearDistance, max(10*state['maxSceneSize'], 2*nearDistance), 1]
            zoom = cMath.tan(0.5*fieldOfView*np.pi/180)*0.5*state['maxSceneSize']/perspective
            SC.renderer.SetModelView(zoom=zoom, rotationVector=list(rotationVector), centerPoint=[0, 0, 0], viewID=viewID)
            image = np.asarray(SC.renderer.RedrawAndGetImage(useRaytracer=True, viewID=viewID), dtype=np.uint8)
            (height, width) = image.shape[0:2]
            message = Image(height=height, width=width, encoding='rgb8', step=3*width,
                            data=array.array('B', np.ascontiguousarray(image).tobytes()))
            message.header.stamp = TimeToStamp(t)
            message.header.frame_id = frameId
            if worldFrameId is not None:
                self.PublishTransforms([(worldFrameId, frameId) + _MarkerFrame(mbs, marker)], t)
            return message
        return self.AddPublisher(Image, topic, period=period, function=Function)

    #%%+++ Exudyn commanding a robot reached by ROS 2 (case B)
    def AddJointTrajectoryPublisher(self, jointNames, topic=standardTopics['jointTrajectory']):
        """a publisher of trajectory_msgs/JointTrajectory for the joints jointNames of a robot reached by ROS 2

        Args:
            jointNames: the names of the joints of the robot
            topic: the topic of its joint trajectory controller

        Returns:
            the JointTrajectoryCommand, with Send and SendTrajectory
        """
        command = self._AddTopic(JointTrajectoryCommand, 'trajectory_msgs/JointTrajectory', topic, True)
        command.jointNames = list(jointNames)
        return command

    def AddJointStateSubscriber(self, topic=standardTopics['jointStates'], jointNames=None, robot=None, gravityCompensation=True):
        """a subscription of sensor_msgs/JointState of a robot reached by ROS 2; with robot, a digital twin: the joints of
        the model of robot follow the received positions and velocities by its PD control

        Args:
            topic: the topic
            jointNames: the names of the joints; None: those of the messages (or, with robot, those of the robot)
            robot: None, or a Robot whose model was created by CreateKinematicTree, with PDcontrol at each link
            gravityCompensation: with robot, True: the model compensates gravity at the received joint coordinates (see
                ROSInterface); the same value for all functions that command the robot

        Returns:
            the JointStateReceiver, with Positions and Velocities
        """
        receiver = self._AddTopic(JointStateReceiver, 'sensor_msgs/JointState', topic, False)
        receiver.jointNames = None if jointNames is None else list(jointNames)
        if robot is not None:
            model = self._RobotModel(robot, jointNames)
            model.StartCommands(gravityCompensation)
            def Callback(message):
                names = [name for name in message.name if name in model.jointNames]
                q = receiver.Positions(names)
                q_t = receiver.Velocities(names) if len(message.velocity) == len(message.name) else None
                model.SetCoordinates(model.Indices(names), q, q_t)
            receiver.callback = Callback
        return receiver

    def AddVelocityPublisher(self, topic=standardTopics['cmdVel']):
        """a publisher of geometry_msgs/Twist for the cmd_vel of a mobile base reached by ROS 2

        Args:
            topic: the topic of the velocity commands

        Returns:
            the VelocityCommand, with Send
        """
        return self._AddTopic(VelocityCommand, 'geometry_msgs/Twist', topic, True)

    def AddOdometrySubscriber(self, topic=standardTopics['odom']):
        """a subscription of nav_msgs/Odometry of a mobile base reached by ROS 2

        Args:
            topic: the topic of the odometry

        Returns:
            the OdometryReceiver, with Pose and Velocity
        """
        return self._AddTopic(OdometryReceiver, 'nav_msgs/Odometry', topic, False)

    #%%+++ running
    def SpinOnce(self, mbs=None, t=None):
        """receive the messages, apply the commands to the models of the robots and publish what is due at time t; called
        in each step by AddToSystem, or by the PreStepUserFunction of the model

        Args:
            mbs: the MainSystem; None: only receive, and publish the clock
            t: the simulation time; None: the time of the last call

        Returns:
            True
        """
        if t is not None:
            self.time = float(t)
        for i in range(self.maxCallbacksPerSpin):
            count = self.callbackCount
            self.executor.spin_once(timeout_sec=0)
            if self.callbackCount == count:
                break
        if mbs is not None:
            for model in self.robotModels.values():
                if model.commanded:
                    model.Write(self.time)
        for topic in self.topics:
            if mbs is not None or topic is self.clockTopic:
                topic._Update(mbs, self.time)
        return True

    def AddToSystem(self, mbs):
        """set the PreStepUserFunction of mbs to SpinOnce; a model with a PreStepUserFunction of its own calls
        SpinOnce(mbs, t) in it instead"""
        mbs.SetPreStepUserFunction(self.SpinOnce)

    def Shutdown(self):
        """destroy the node; rclpy.shutdown() if this interface called rclpy.init()"""
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        if self.ownsContext and self.rclpy.ok():
            self.rclpy.shutdown()
