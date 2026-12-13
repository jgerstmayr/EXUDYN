#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  The ROS 2 interface exudyn.robotics.rosInterface against an emulation of rclpy
#           (rclpyEmulation.py, level A of docs/dev/design/ROS2tests.md): a robot in Exudyn
#           publishing its joint states and its tool and commanded by joint trajectories, joint
#           commands and tool poses (case A), held against gravity by the compensation of the interface;
#           a differential drive by cmd_vel with odometry and tf;
#           a laser scan by the general contact; a camera image by the raytracer; Exudyn commanding a
#           robot and following it as digital twin (case B); the clock, the namespace and the
#           ImportError without rclpy. Level B: the fields of the emulated messages against the
#           message definitions of rosbags, if installed.
#
# Usage:    pytest python/testing/test_rosInterface.py
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpyEmulation

import exudyn as exu
from exudyn.utilities import *
import exudyn.graphics as graphics
from exudyn.robotics import Robot, RobotLink, VRobotLink
import exudyn.robotics.rosInterface as rosInterface


@pytest.fixture
def bus():
    """the emulation as rclpy, a new bus per test"""
    bus = rclpyEmulation.Install()
    yield bus
    rclpyEmulation.Uninstall()


def Solve(mbs, endTime, h=1e-3):
    mbs.Assemble()
    simulationSettings = exu.SimulationSettings()
    simulationSettings.timeIntegration.numberOfSteps = int(round(endTime/h))
    simulationSettings.timeIntegration.endTime = endTime
    simulationSettings.timeIntegration.verboseMode = 0
    simulationSettings.solution.file.write = False
    mbs.SolveDynamic(simulationSettings)


def TwoLinkRobot(gripper=False, gravity=[0, 0, 0]):
    """a planar arm of two links about z, links of 0.5 m along x, under PD control; with gripper a prismatic finger"""
    robot = Robot(gravity=gravity)
    inertia = 0.01*np.eye(3)
    (P, D) = (500., 50.)
    robot.AddLink(RobotLink(mass=1, COM=[0.25, 0, 0], inertia=inertia, jointType='Rz', preHT=exu.HT(), PDcontrol=(P, D)))
    robot.AddLink(RobotLink(mass=1, COM=[0.25, 0, 0], inertia=inertia, jointType='Rz', preHT=exu.HT(translation=[0.5, 0, 0]), PDcontrol=(P, D)))
    if gripper:
        robot.AddLink(RobotLink(mass=0.1, COM=[0, 0, 0], inertia=0.001*np.eye(3), jointType='Py', preHT=exu.HT(translation=[0.5, 0, 0]),
                                PDcontrol=(P, D)))
    robot.tool.HT = exu.HT(translation=[0.5, 0, 0])
    return robot


def Angle(q):
    """the angle about z of a geometry_msgs/Quaternion"""
    return 2*np.arctan2(q.z, q.w)


#%%+++ case A: a robot in Exudyn
def testJointStatesAndTrajectory(bus):
    """joint states at their period with the simulation time as stamp; a joint trajectory reached by the PD control"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = TwoLinkRobot()
    tree = robot.CreateKinematicTree(mbs)
    ros = rosInterface.ROSInterface(nodeName='exudyn')
    states = ros.AddJointStatePublisher(robot, jointNames=['shoulder', 'elbow'], period=0.1)
    ros.AddJointTrajectorySubscriber(robot)
    mTool = mbs.AddMarker(MarkerKinematicTreeRigid(objectNumber=tree['objectKinematicTree'], linkNumber=1, localHT=robot.tool.HT))
    ros.AddPosePublisher(mbs, mTool, period=0.5)
    ros.AddToSystem(mbs)

    planner = rclpyEmulation.create_node('planner')
    command = planner.create_publisher(sys.modules['trajectory_msgs.msg'].JointTrajectory, '/joint_trajectory_controller/joint_trajectory', 10)
    Point = sys.modules['trajectory_msgs.msg'].JointTrajectoryPoint
    Duration = sys.modules['builtin_interfaces.msg'].Duration
    message = sys.modules['trajectory_msgs.msg'].JointTrajectory(joint_names=['elbow', 'shoulder'])
    message.points = [Point(positions=[0.5, 0.2], time_from_start=Duration(sec=0, nanosec=500000000)),
                      Point(positions=[1.0, 0.4], time_from_start=Duration(sec=1, nanosec=0))]
    command.publish(message)
    Solve(mbs, 2.)

    published = bus.Messages('/joint_states')
    assert len(published) == 21 #the PreStepUserFunction at the end time of each step: t = 0.001, 0.1, ..., 2.0
    assert states.count == 21
    assert published[3].header.stamp.sec == 0 and published[3].header.stamp.nanosec == 300000000
    assert list(published[-1].name) == ['shoulder', 'elbow']
    assert np.allclose(published[-1].position, [0.4, 1.0], atol=2e-3)
    assert np.allclose(published[-1].velocity, [0, 0], atol=2e-2)
    q = mbs.GetObjectOutputBody(tree['objectKinematicTree'], exu.OutputVariableType.Coordinates)
    assert np.allclose(q, [0.4, 1.0], atol=1e-3)

    poses = bus.Messages('/tool_pose')
    assert len(poses) == 5
    pose = poses[-1].pose #at t = 2, after the end of the trajectory
    assert np.isclose(pose.position.x, 0.5*np.cos(0.4) + 0.5*np.cos(1.4), atol=2e-3)
    assert np.isclose(pose.position.y, 0.5*np.sin(0.4) + 0.5*np.sin(1.4), atol=2e-3)
    assert np.isclose(Angle(pose.orientation), 1.4, atol=2e-3)
    transforms = bus.Messages('/tf')
    assert transforms[-1].transforms[0].child_frame_id == 'tool0' and transforms[-1].transforms[0].header.frame_id == 'world'
    ros.Shutdown()
    assert not rclpyEmulation.ok()


def testJointCommandsAndToolPose(bus):
    """a gripper by Float64MultiArray, then the tool moved to a pose by the inverse kinematics"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = TwoLinkRobot(gripper=True)
    robot.CreateKinematicTree(mbs)
    arm = TwoLinkRobot()
    ros = rosInterface.ROSInterface()
    ros.AddJointCommandSubscriber(robot, ['joint3'], topic='gripper_controller/commands', duration=0.2)
    ros.AddToolPoseSubscriber(robot, ikRobot=arm, jointIndices=[0, 1], duration=0.5)
    ros.AddToSystem(mbs)

    node = rclpyEmulation.create_node('commands')
    gripper = node.create_publisher(sys.modules['std_msgs.msg'].Float64MultiArray, '/gripper_controller/commands', 10)
    gripper.publish(sys.modules['std_msgs.msg'].Float64MultiArray(data=[0.03]))
    target = node.create_publisher(sys.modules['geometry_msgs.msg'].PoseStamped, '/target_pose', 10)
    qTarget = [0.3, 0.9]
    HT = arm.GetGlobalToolHT(qTarget)
    message = sys.modules['geometry_msgs.msg'].PoseStamped()
    (message.pose.position.x, message.pose.position.y, message.pose.position.z) = [float(v) for v in HT.translation]
    message.pose.orientation = rosInterface._Quaternion(HT.rotation)
    target.publish(message)
    Solve(mbs, 1.)
    q = mbs.GetObjectOutputBody(robot.modelData['objectKinematicTree'], exu.OutputVariableType.Coordinates)
    assert np.allclose(q, qTarget + [0.03], atol=1e-3)


def HoldUnderGravity(gravityCompensation, modelForce=None):
    """the two link arm in the vertical plane x-y, gravity along -y, commanded by a joint trajectory to qHold and held
    there; returns (q at the end, jointForceVector, robot, qHold)"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = TwoLinkRobot(gravity=[0, -9.81, 0])
    tree = robot.CreateKinematicTree(mbs)
    oKT = tree['objectKinematicTree']
    ros = rosInterface.ROSInterface()
    ros.AddJointTrajectorySubscriber(robot, gravityCompensation=gravityCompensation)
    ros.AddToSystem(mbs)
    if modelForce is not None: #a joint force of the model, to which the compensation is added
        mbs.SetObjectParameter(oKT, 'jointForceVector', modelForce)
    qHold = [0.3, -0.5]
    planner = rosInterface.ROSInterface(nodeName='planner')
    planner.AddJointTrajectoryPublisher(['joint1', 'joint2']).Send([0.5], [qHold])
    Solve(mbs, 2.)
    q = mbs.GetObjectOutputBody(oKT, exu.OutputVariableType.Coordinates)
    return (np.array(q), np.array(mbs.GetObjectParameter(oKT, 'jointForceVector')), robot, qHold)


def testGravityCompensation(bus):
    """a robot held by the trajectory controller under gravity: at the commanded coordinates with the compensation,
    sagging by about the static torque over the P gain without it; a joint force of the model is kept"""
    (q, force, robot, qHold) = HoldUnderGravity(True)
    staticTorques = robot.GetKinematicChain().StaticTorques(qHold)
    assert np.allclose(force, -staticTorques, rtol=0, atol=1e-12)
    assert np.max(np.abs(q - qHold)) < 1e-8, q - qHold #1e-10; without the compensation 2e-2
    assert abs(staticTorques[0]) > 5 #about 9.81*(0.25 + 0.75)*cos(0.3)

    (q, force, robot, qHold) = HoldUnderGravity(False)
    assert np.all(force == 0) #not written
    assert np.max(np.abs(q - qHold)) > 1e-2, q - qHold #sags by 0.019 rad at P = 500
    assert q[0] < qHold[0] #downwards

    modelForce = [2., -1.]
    (q, force, robot, qHold) = HoldUnderGravity(True, modelForce)
    assert np.allclose(force, np.array(modelForce) - robot.GetKinematicChain().StaticTorques(qHold), rtol=0, atol=1e-12)
    assert q[0] > qHold[0] #the positive joint force of the model moves the first joint up


def testGravityCompensationSameForARobot(bus):
    """the functions that command a robot take the same gravityCompensation; a floating base is refused"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = TwoLinkRobot(gripper=True, gravity=[0, -9.81, 0])
    robot.CreateKinematicTree(mbs)
    ros = rosInterface.ROSInterface()
    ros.AddJointTrajectorySubscriber(robot, gravityCompensation=False)
    with pytest.raises(ValueError, match='gravityCompensation=False already'):
        ros.AddJointCommandSubscriber(robot, ['joint3'])
    ros.AddJointCommandSubscriber(robot, ['joint3'], gravityCompensation=False)

    floating = TwoLinkRobot(gravity=[0, -9.81, 0])
    floating.CreateKinematicTree(mbs, floatingBase=RigidBodyInertia(mass=10, inertiaTensor=np.eye(3)))
    with pytest.raises(ValueError, match='floating base'):
        ros.AddJointTrajectorySubscriber(floating)


def testMobileBase(bus):
    """a differential drive by cmd_vel: odometry, tf, the wheels, and the stop after the timeout"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = Robot(gravity=[0, 0, 0])
    (P, D) = (2e4, 2e3)
    for jointType in ['Px', 'Py', 'Rz']:
        robot.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=0.1*np.eye(3), jointType=jointType, PDcontrol=(P, D)))
    for y in [0.2, -0.2]:
        robot.AddLink(RobotLink(mass=0.1, COM=[0, 0, 0], inertia=0.01*np.eye(3), jointType='Ry', parent=2,
                                preHT=exu.HT(translation=[0, y, 0.1]), PDcontrol=(10., 1.)))
    robot.CreateKinematicTree(mbs)
    ros = rosInterface.ROSInterface(namespace='turtle')
    (cmdVel, odom) = ros.AddMobileBase(robot, wheelJoints=[3, 4], wheelRadius=0.1, track=0.4, period=0.1, timeout=0.5)
    ros.AddToSystem(mbs)

    Twist = sys.modules['geometry_msgs.msg'].Twist
    node = rclpyEmulation.create_node('teleop')
    publisher = node.create_publisher(Twist, '/turtle/cmd_vel', 10)
    message = Twist()
    message.linear.x = 0.5
    message.angular.z = 0.5
    publisher.publish(message)
    Solve(mbs, 1.5) #the command at t=0, the timeout at 0.5

    q = mbs.GetObjectOutputBody(robot.modelData['objectKinematicTree'], exu.OutputVariableType.Coordinates)
    phi = 0.25 #turned 0.5 s with 0.5 rad/s, on a circle of radius 1
    assert np.allclose(q[0:3], [np.sin(phi), 1 - np.cos(phi), phi], atol=2e-3)
    assert np.allclose(q[3:5], [(0.5 - 0.2*0.5)/0.1*0.5, (0.5 + 0.2*0.5)/0.1*0.5], atol=1e-2)
    messages = bus.Messages('/turtle/odom')
    assert len(messages) == 16 and odom.count == 16 and cmdVel.count == 1
    middle = messages[3] #t = 0.3, moving
    assert middle.header.frame_id == 'odom' and middle.child_frame_id == 'base_link'
    assert np.isclose(middle.twist.twist.linear.x, 0.5, atol=1e-2) and np.isclose(middle.twist.twist.angular.z, 0.5, atol=1e-2)
    assert abs(middle.twist.twist.linear.y) < 1e-2
    assert np.isclose(messages[-1].pose.pose.position.x, np.sin(phi), atol=2e-3)
    assert np.isclose(Angle(messages[-1].pose.pose.orientation), phi, atol=2e-3)
    assert abs(messages[-1].twist.twist.linear.x) < 1e-3
    assert bus.Messages('/turtle/tf')[-1].transforms[0].child_frame_id == 'base_link'


def testLaserScan(bus):
    """the ranges of a scanner to a wall in front and nothing behind"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    wall = graphics.Brick(centerPoint=[2.1, 0, 0.5], size=[0.2, 4, 1], color=graphics.color.grey)
    oGround = mbs.CreateGround(graphicsDataList=[wall])
    mGround = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oGround))
    (points, triangles) = graphics.ToPointsAndTrigs(wall)
    contactIndex = mbs.CreateDistanceSensorGeometry(points, triangles, rigidBodyMarkerIndex=mGround, searchTreeCellSize=[4, 4, 1])
    oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2]*3), referencePosition=[0, 0, 0.25], gravity=[0, 0, 0])
    mScanner = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBody))
    ros = rosInterface.ROSInterface()
    scan = ros.AddLaserScanPublisher(mbs, contactIndex, mScanner, angleMin=-np.pi, angleMax=np.pi*0.5, numberOfRays=7, rangeMax=5.,
                                     period=0.05, worldFrameId='odom')
    ros.AddToSystem(mbs)
    Solve(mbs, 0.1)
    message = bus.Messages('/scan')[-1]
    assert scan.count == 3
    assert message.header.frame_id == 'laser' and np.isclose(message.angle_increment, 0.25*np.pi)
    ranges = list(message.ranges) #angles -180, -135, ..., 90 degrees
    assert np.isclose(ranges[4], 2., atol=1e-6)               #straight to the wall
    assert np.isclose(ranges[5], 2.*np.sqrt(2), atol=1e-6)    #45 degrees
    assert ranges[0] == np.inf and ranges[2] == np.inf and ranges[6] == np.inf
    assert bus.Messages('/tf')[-1].transforms[0].child_frame_id == 'laser'


def testCameraImage(bus):
    """the image of a camera looking along x at a red box, raytraced without a window"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=8),
                                       graphics.Brick(centerPoint=[3, 0, 0.5], size=[0.5, 0.5, 1], color=graphics.color.red),
                                       graphics.Brick(centerPoint=[0, 3, 0.5], size=[0.5, 0.5, 1], color=graphics.color.green)])
    oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.1]*3), referencePosition=[0, 0, 0.5], gravity=[0, 0, 0],
                                graphicsDataList=[graphics.Brick(centerPoint=[-0.05, 0, 0], size=[0.04, 0.1, 0.1])]) #behind the camera
    mCamera = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBody))
    ros = rosInterface.ROSInterface()
    ros.AddCameraPublisher(SC, mCamera, size=(80, 60), fieldOfView=40, period=1.)
    ros.AddToSystem(mbs)
    Solve(mbs, 0.01)
    message = bus.Messages('/camera/image_raw')[-1]
    assert (message.width, message.height, message.encoding, message.step) == (80, 60, 'rgb8', 240)
    image = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape((60, 80, 3)).astype(int)
    center = image[25:35, 35:45]
    assert np.all(center[:, :, 0] > center[:, :, 1] + 40), center[0, 0] #the red box in the middle
    green = (image[:, :, 1] > image[:, :, 0] + 40).sum()
    assert green == 0 #the green box is to the left, outside the view


def testCameraInsideItsBody(bus):
    """a camera on a body without graphicsDataList sits inside the box of its inertia, which CreateRigidBody draws: the
    image has one colour, unless nearDistance leaves the box out"""
    def Image(nearDistance):
        SC = exu.SystemContainer()
        mbs = SC.AddSystem()
        mbs.CreateGround(graphicsDataList=[graphics.CheckerBoard(point=[0, 0, 0], size=8),
                                           graphics.Brick(centerPoint=[3, 0, 0.5], size=[0.5, 0.5, 1], color=graphics.color.red)])
        oBody = mbs.CreateRigidBody(inertia=InertiaCuboid(1000, [0.2]*3), referencePosition=[0, 0, 0.5], gravity=[0, 0, 0])
        mCamera = mbs.AddMarker(MarkerBodyRigid(bodyNumber=oBody))
        ros = rosInterface.ROSInterface()
        ros.AddCameraPublisher(SC, mCamera, topic='/camera%s' % nearDistance, size=(80, 60), fieldOfView=40, period=1.,
                               nearDistance=nearDistance)
        ros.AddToSystem(mbs)
        Solve(mbs, 0.01)
        message = bus.Messages('/camera%s' % nearDistance)[-1]
        return np.frombuffer(bytes(message.data), dtype=np.uint8).reshape((60, 80, 3)).astype(int)

    image = Image(None)
    assert np.all(image == image[0, 0]) #the inside of the box
    image = Image(0.15) #beyond the half edge 0.1 of the box
    center = image[25:35, 35:45]
    assert np.all(center[:, :, 0] > center[:, :, 1] + 40), center[0, 0] #the red box in the middle


#%%+++ case B: Exudyn commanding a robot reached by ROS 2
def testCommandingARobot(bus):
    """a joint trajectory sent to a robot (here a second interface with a simulated robot) and its joint states received;
    a digital twin following joint states"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    robot = TwoLinkRobot()
    robot.CreateKinematicTree(mbs)
    robotSide = rosInterface.ROSInterface(nodeName='robot')
    robotSide.AddJointStatePublisher(robot, jointNames=['a', 'b'], period=0.05)
    robotSide.AddJointTrajectorySubscriber(robot)

    planner = rosInterface.ROSInterface(nodeName='planner')
    command = planner.AddJointTrajectoryPublisher(['a', 'b'])
    states = planner.AddJointStateSubscriber(jointNames=['b', 'a'])
    command.Send([1.], [[0.5, -0.5]], velocities=[[0., 0.]])
    sent = bus.Messages('/joint_trajectory_controller/joint_trajectory')[-1]
    assert list(sent.joint_names) == ['a', 'b'] and sent.points[0].time_from_start.sec == 1

    def PreStep(mbs, t):
        robotSide.SpinOnce(mbs, t)
        planner.SpinOnce(None, t)
        return True
    mbs.SetPreStepUserFunction(PreStep)
    Solve(mbs, 1.5)
    assert np.allclose(states.Positions(), [-0.5, 0.5], atol=2e-3)
    assert np.allclose(states.Positions(['a']), [0.5], atol=2e-3)

    #the digital twin
    SC2 = exu.SystemContainer()
    mbs2 = SC2.AddSystem()
    twin = TwoLinkRobot()
    twin.CreateKinematicTree(mbs2)
    twinSide = rosInterface.ROSInterface(nodeName='twin', namespace='twin')
    twinSide.AddJointStateSubscriber(jointNames=['a', 'b'], robot=twin)
    twinSide.AddToSystem(mbs2)
    node = rclpyEmulation.create_node('realRobot')
    JointState = sys.modules['sensor_msgs.msg'].JointState
    node.create_publisher(JointState, '/twin/joint_states', 10).publish(JointState(name=['b', 'a'], position=[0.2, -0.1]))
    Solve(mbs2, 1.)
    q = mbs2.GetObjectOutputBody(twin.modelData['objectKinematicTree'], exu.OutputVariableType.Coordinates)
    assert np.allclose(q, [-0.1, 0.2], atol=1e-3)


def testVelocityAndOdometry(bus):
    """cmd_vel sent and odometry received, as for a turtle reached by ROS 2"""
    ros = rosInterface.ROSInterface()
    velocity = ros.AddVelocityPublisher('/turtle1/cmd_vel')
    odometry = ros.AddOdometrySubscriber('/turtle1/odom')
    velocity.Send(0.3, -0.2)
    message = bus.Messages('/turtle1/cmd_vel')[-1]
    assert (message.linear.x, message.linear.y, message.angular.z) == (0.3, 0., -0.2)
    assert odometry.Pose() is None

    Odometry = sys.modules['nav_msgs.msg'].Odometry
    node = rclpyEmulation.create_node('turtle')
    message = Odometry()
    message.pose.pose.position.x = 1.
    message.pose.pose.orientation = rosInterface._Quaternion(RotationMatrixZ(0.7))
    message.twist.twist.linear.x = 0.3
    node.create_publisher(Odometry, '/turtle1/odom', 10).publish(message)
    ros.SpinOnce()
    assert np.allclose(odometry.Pose(), [1., 0., 0.7]) and np.allclose(odometry.Velocity(), [0.3, 0, 0])


#%%+++ clock, names, errors
def testClockAndStamps(bus):
    """/clock with the simulation time; stamps of fractional times; generic publishers and subscriptions"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    mbs.CreateMassPoint(mass=1, referencePosition=[0, 0, 0], gravity=[0, 0, 0])
    ros = rosInterface.ROSInterface(publishClock=True, clockPeriod=0.01)
    received = []
    ros.AddSubscriber('std_msgs/String', 'chatter', callback=lambda message: received.append(message.data))
    talker = ros.AddPublisher('std_msgs/String', 'chatter')
    talker.Publish(sys.modules['std_msgs.msg'].String(data='hello'))
    ros.AddToSystem(mbs)
    Solve(mbs, 0.1)
    clock = bus.Messages('/clock')
    assert len(clock) == 11 and clock[1].clock.nanosec == 10000000
    assert received == ['hello']
    stamp = rosInterface.TimeToStamp(12.3456789)
    assert (stamp.sec, stamp.nanosec) == (12, 345678900)
    assert np.isclose(rosInterface.StampToTime(stamp), 12.3456789)


def testErrors(bus):
    """a robot without its model, without PD control, and unknown joint names"""
    SC = exu.SystemContainer()
    mbs = SC.AddSystem()
    ros = rosInterface.ROSInterface()
    robot = TwoLinkRobot()
    with pytest.raises(ValueError, match='CreateKinematicTree'):
        ros.AddJointStatePublisher(robot)
    robot.CreateKinematicTree(mbs)
    with pytest.raises(ValueError, match='2 joints'):
        ros.AddJointStatePublisher(robot, jointNames=['a'])
    with pytest.raises(ValueError, match='unknown joint names'):
        ros.AddJointCommandSubscriber(robot, ['joint7'])
    robotNoPD = Robot(gravity=[0, 0, 0])
    robotNoPD.AddLink(RobotLink(mass=1, COM=[0, 0, 0], inertia=np.eye(3), jointType='Rz'))
    robotNoPD.CreateKinematicTree(mbs)
    with pytest.raises(ValueError, match='PDcontrol'):
        ros.AddJointTrajectorySubscriber(robotNoPD)


def testImportErrorWithoutRclpy(monkeypatch):
    """without rclpy, ROSInterface raises an ImportError that says where to get it; the module itself imports"""
    rclpyEmulation.Uninstall()
    monkeypatch.setitem(sys.modules, 'rclpy', None) #import rclpy raises ImportError, also where ROS 2 is installed
    with pytest.raises(ImportError, match='RoboStack'):
        rosInterface.ROSInterface()


def testEmulatedMessagesCheckTypes(bus):
    """the emulated messages refuse what rclpy refuses: numpy arrays in sequences, ints in float fields, unknown fields"""
    JointState = sys.modules['sensor_msgs.msg'].JointState
    with pytest.raises(AssertionError):
        JointState(position=np.array([1., 2.]))
    with pytest.raises(AssertionError):
        sys.modules['geometry_msgs.msg'].Vector3(x=1)
    with pytest.raises(AttributeError):
        JointState(positions=[1.])
    JointState(position=[1., 2.], name=['a', 'b']) #fine


#%%+++ level B: the message definitions of ROS 2 by rosbags
def testMessageDefinitionsAgainstRosbags():
    """the fields and types of the emulated messages are those of ROS 2 Lyrical (and Jazzy)"""
    typesys = pytest.importorskip('rosbags.typesys')
    for store in ['ROS2_LYRICAL', 'ROS2_JAZZY']:
        if not hasattr(typesys.Stores, store):
            continue
        typestore = typesys.get_typestore(getattr(typesys.Stores, store))
        def TypeString(node):
            (kind, value) = node
            if kind.name == 'BASE':
                return value[0]
            if kind.name == 'NAME':
                return value.replace('/msg/', '/')
            return TypeString(value[0]) + '[' + (str(value[1]) if kind.name == 'ARRAY' else '') + ']'
        for (typeName, fields) in rclpyEmulation.messageDefinitions.items():
            (package, name) = typeName.split('/')
            definition = typestore.fielddefs[package + '/msg/' + name][1]
            assert {field: TypeString(node) for (field, node) in definition} == fields, (store, typeName)
