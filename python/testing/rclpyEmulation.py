#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
# This is an EXUDYN test file
#
# Details:  An emulation of rclpy, the Python client library of ROS 2, and of the messages that
#           exudyn.robotics.rosInterface uses, for the tests without a ROS installation (level A of
#           docs/dev/design/ROS2tests.md). One in-process bus: a publisher hands a copy of the message
#           to each subscription of its topic; an executor runs one queued callback per spin_once, as
#           rclpy does. The messages have the fields of ROS 2 (Lyrical) with their types and defaults,
#           and check what is assigned as the messages of rclpy do: a float field takes only a float,
#           an integer field only an int, a sequence a list, tuple or array.array of such values (a
#           fixed-size array also a numpy array), a nested message only its type; a field that does
#           not exist raises AttributeError. test_rosInterface.py compares the fields and their types
#           with the message definitions of rosbags, where installed (level B).
#
# Usage:    import rclpyEmulation; bus = rclpyEmulation.Install() - before importing what uses rclpy;
#           rclpyEmulation.Uninstall() removes the modules again
#
# Author:   Johannes Gerstmayr (Maintainer / Prompting)
# AI-use:   Implemented by Anthropic Claude Code
# Date:     2026-12-05
# Copyright:This file is part of Exudyn. Exudyn is free software: see 'LICENSE.txt'
#
#+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

import array
import copy
import sys
import types

#%%+++ the messages: name -> {field: type}, the types written as in the .msg files of ROS 2: a base type, a message
#'package/Name', and '[]' for a sequence or '[N]' for an array of fixed size
messageDefinitions = {
    'builtin_interfaces/Time': {'sec': 'int32', 'nanosec': 'uint32'},
    'builtin_interfaces/Duration': {'sec': 'int32', 'nanosec': 'uint32'},
    'std_msgs/Header': {'stamp': 'builtin_interfaces/Time', 'frame_id': 'string'},
    'std_msgs/String': {'data': 'string'},
    'std_msgs/MultiArrayDimension': {'label': 'string', 'size': 'uint32', 'stride': 'uint32'},
    'std_msgs/MultiArrayLayout': {'dim': 'std_msgs/MultiArrayDimension[]', 'data_offset': 'uint32'},
    'std_msgs/Float64MultiArray': {'layout': 'std_msgs/MultiArrayLayout', 'data': 'float64[]'},
    'geometry_msgs/Vector3': {'x': 'float64', 'y': 'float64', 'z': 'float64'},
    'geometry_msgs/Point': {'x': 'float64', 'y': 'float64', 'z': 'float64'},
    'geometry_msgs/Quaternion': {'x': 'float64', 'y': 'float64', 'z': 'float64', 'w': 'float64'},
    'geometry_msgs/Pose': {'position': 'geometry_msgs/Point', 'orientation': 'geometry_msgs/Quaternion'},
    'geometry_msgs/PoseStamped': {'header': 'std_msgs/Header', 'pose': 'geometry_msgs/Pose'},
    'geometry_msgs/PoseWithCovariance': {'pose': 'geometry_msgs/Pose', 'covariance': 'float64[36]'},
    'geometry_msgs/Twist': {'linear': 'geometry_msgs/Vector3', 'angular': 'geometry_msgs/Vector3'},
    'geometry_msgs/TwistWithCovariance': {'twist': 'geometry_msgs/Twist', 'covariance': 'float64[36]'},
    'geometry_msgs/Transform': {'translation': 'geometry_msgs/Vector3', 'rotation': 'geometry_msgs/Quaternion'},
    'geometry_msgs/TransformStamped': {'header': 'std_msgs/Header', 'child_frame_id': 'string', 'transform': 'geometry_msgs/Transform'},
    'sensor_msgs/JointState': {'header': 'std_msgs/Header', 'name': 'string[]', 'position': 'float64[]', 'velocity': 'float64[]',
                               'effort': 'float64[]'},
    'sensor_msgs/Image': {'header': 'std_msgs/Header', 'height': 'uint32', 'width': 'uint32', 'encoding': 'string', 'is_bigendian': 'uint8',
                          'step': 'uint32', 'data': 'uint8[]'},
    'sensor_msgs/LaserScan': {'header': 'std_msgs/Header', 'angle_min': 'float32', 'angle_max': 'float32', 'angle_increment': 'float32',
                              'time_increment': 'float32', 'scan_time': 'float32', 'range_min': 'float32', 'range_max': 'float32',
                              'ranges': 'float32[]', 'intensities': 'float32[]'},
    'nav_msgs/Odometry': {'header': 'std_msgs/Header', 'child_frame_id': 'string', 'pose': 'geometry_msgs/PoseWithCovariance',
                          'twist': 'geometry_msgs/TwistWithCovariance'},
    'trajectory_msgs/JointTrajectoryPoint': {'positions': 'float64[]', 'velocities': 'float64[]', 'accelerations': 'float64[]',
                                             'effort': 'float64[]', 'time_from_start': 'builtin_interfaces/Duration'},
    'trajectory_msgs/JointTrajectory': {'header': 'std_msgs/Header', 'joint_names': 'string[]', 'points': 'trajectory_msgs/JointTrajectoryPoint[]'},
    'tf2_msgs/TFMessage': {'transforms': 'geometry_msgs/TransformStamped[]'},
    'rosgraph_msgs/Clock': {'clock': 'builtin_interfaces/Time'},
    }

integerTypes = {'int8', 'uint8', 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64'}
floatTypes = {'float32', 'float64'}
messageClasses = {} #name -> class


def SplitType(fieldType):
    """(element type, size): size None for a single value, 0 for a sequence, N for an array of fixed size"""
    if not fieldType.endswith(']'):
        return (fieldType, None)
    (element, size) = fieldType[:-1].split('[')
    return (element, int(size) if size else 0)


def DefaultValue(fieldType):
    """the value of a new message, as rclpy fills it"""
    (element, size) = SplitType(fieldType)
    if size is None:
        if element in messageDefinitions:
            return messageClasses[element]()
        return 0. if element in floatTypes else ('' if element == 'string' else (False if element == 'bool' else 0))
    return [DefaultValue(element) for i in range(size)]


def IsElement(value, element):
    """True if value is a valid single value of the type element"""
    if element in floatTypes:
        return isinstance(value, float)
    if element in integerTypes:
        return isinstance(value, int) and not isinstance(value, bool)
    if element == 'string':
        return isinstance(value, str)
    if element == 'bool':
        return isinstance(value, bool)
    return isinstance(value, messageClasses[element])


def CheckValue(typeName, field, fieldType, value):
    """raise AssertionError, as rclpy does, if value does not fit the field"""
    (element, size) = SplitType(fieldType)
    if size is None:
        ok = IsElement(value, element)
    else:
        if isinstance(value, array.array):
            values = list(value)
        elif type(value).__module__ == 'numpy' and size > 0: #rclpy keeps fixed-size arrays of numbers as numpy arrays
            values = [float(v) if element in floatTypes else int(v) for v in value]
        elif isinstance(value, (list, tuple)):
            values = value
        else:
            values = None
        ok = values is not None and (size == 0 or len(values) == size) and all(IsElement(v, element) for v in values)
    if not ok:
        raise AssertionError("rclpyEmulation: the '" + field + "' field of " + typeName + " must be of type " + fieldType
                             + ', not ' + repr(value)[:80])


class Message:
    """the base of the emulated messages: the fields of the definition with their defaults, set by keyword arguments"""
    __slots__ = ()
    typeName = ''

    def __init__(self, **kwargs):
        for (field, fieldType) in messageDefinitions[self.typeName].items():
            object.__setattr__(self, field, DefaultValue(fieldType))
        for (field, value) in kwargs.items():
            setattr(self, field, value)

    def __setattr__(self, field, value):
        fields = messageDefinitions[self.typeName]
        if field not in fields:
            raise AttributeError("rclpyEmulation: " + self.typeName + " has no field '" + field + "'")
        CheckValue(self.typeName, field, fields[field], value)
        object.__setattr__(self, field, value)

    def __repr__(self):
        return self.typeName + '(' + ', '.join(field + '=' + repr(getattr(self, field)) for field in self.__slots__) + ')'

    def __eq__(self, other):
        return type(self) is type(other) and all(getattr(self, field) == getattr(other, field) for field in self.__slots__)


for (typeName, fields) in messageDefinitions.items():
    messageClasses[typeName] = type(typeName.split('/')[1], (Message,), {'__slots__': tuple(fields), 'typeName': typeName})


#%%+++ the bus
class Bus:
    """the topics of all emulated nodes: what was published (as copies) and the subscriptions"""
    def __init__(self):
        self.published = {}     #topic -> list of published messages
        self.subscriptions = {} #topic -> list of Subscription
        self.topicTypes = {}    #topic -> message class

    def Register(self, topic, messageType):
        """one message type per topic, as ROS 2 connects only publishers and subscriptions of the same type"""
        if self.topicTypes.setdefault(topic, messageType) is not messageType:
            raise TypeError('rclpyEmulation: topic ' + topic + ' has the type ' + self.topicTypes[topic].typeName
                            + ', not ' + messageType.typeName)

    def Messages(self, topic):
        """the messages published on topic so far"""
        return self.published.get(topic, [])

    def Topics(self):
        """the names of the topics with a publisher or a subscription"""
        return sorted(self.topicTypes)


bus = Bus()


def ResolveName(name, namespace):
    """the full name of a topic as ROS 2 resolves it: absolute names stay, relative ones go into the namespace of the node"""
    if name.startswith('/'):
        return name
    return namespace.rstrip('/') + '/' + name


class Publisher:
    """node.create_publisher"""
    def __init__(self, messageType, topic):
        self.messageType = messageType
        self.topic_name = topic

    def publish(self, message):
        """the message goes to the bus and to the queue of each subscription of the topic"""
        if not isinstance(message, self.messageType):
            raise TypeError('rclpyEmulation: publish on ' + self.topic_name + ' expects ' + self.messageType.typeName)
        bus.published.setdefault(self.topic_name, []).append(copy.deepcopy(message))
        for subscription in bus.subscriptions.get(self.topic_name, []):
            subscription.queue.append(copy.deepcopy(message))


class Subscription:
    """node.create_subscription"""
    def __init__(self, messageType, topic, callback):
        self.messageType = messageType
        self.topic_name = topic
        self.callback = callback
        self.queue = []


class Logger:
    """node.get_logger(): the lines are kept in a list"""
    def __init__(self):
        self.lines = []

    def info(self, text):
        self.lines += ['INFO ' + text]

    def warning(self, text):
        self.lines += ['WARN ' + text]

    warn = warning

    def error(self, text):
        self.lines += ['ERROR ' + text]


class Node:
    """rclpy.node.Node, with the functions the interface uses"""
    def __init__(self, node_name, namespace=None):
        if not context['initialized']:
            raise RuntimeError('rclpyEmulation: rclpy.init() has not been called')
        self.name = node_name
        self.namespace = '/' + (namespace or '').strip('/')
        self.subscriptions = []
        self.logger = Logger()
        self.destroyed = False

    def get_name(self):
        return self.name

    def get_namespace(self):
        return self.namespace

    def get_logger(self):
        return self.logger

    def create_publisher(self, msg_type, topic, qos_profile):
        topic = ResolveName(topic, self.namespace)
        bus.Register(topic, msg_type)
        return Publisher(msg_type, topic)

    def create_subscription(self, msg_type, topic, callback, qos_profile):
        topic = ResolveName(topic, self.namespace)
        bus.Register(topic, msg_type)
        subscription = Subscription(msg_type, topic, callback)
        bus.subscriptions.setdefault(topic, []).append(subscription)
        self.subscriptions.append(subscription)
        return subscription

    def destroy_node(self):
        for subscription in self.subscriptions:
            bus.subscriptions[subscription.topic_name].remove(subscription)
        self.subscriptions = []
        self.destroyed = True


class SingleThreadedExecutor:
    """rclpy.executors.SingleThreadedExecutor: spin_once runs at most one callback, of the oldest queued message of the
    first subscription with one"""
    def __init__(self, context=None):
        self.nodes = []

    def add_node(self, node):
        self.nodes.append(node)
        return True

    def remove_node(self, node):
        self.nodes.remove(node)

    def spin_once(self, timeout_sec=None):
        for node in self.nodes:
            for subscription in node.subscriptions:
                if subscription.queue:
                    subscription.callback(subscription.queue.pop(0))
                    return

    def shutdown(self, timeout_sec=None):
        self.nodes = []
        return True


context = {'initialized': False}


def init(args=None, context=None):
    if globals()['context']['initialized']:
        raise RuntimeError('rclpyEmulation: rclpy.init() called twice')
    globals()['context']['initialized'] = True


def ok(context=None):
    return globals()['context']['initialized']


def shutdown(context=None):
    if not globals()['context']['initialized']:
        raise RuntimeError('rclpyEmulation: rclpy.shutdown() without rclpy.init()')
    globals()['context']['initialized'] = False


def create_node(node_name, namespace=None):
    return Node(node_name, namespace=namespace)


def spin_once(node, timeout_sec=None):
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.spin_once(timeout_sec)


#%%+++ installing it as rclpy and the message packages
packageNames = ['rclpy'] + sorted({typeName.split('/')[0] for typeName in messageDefinitions})


def Install():
    """put the emulation into sys.modules as rclpy, rclpy.node, rclpy.executors and the message packages; a new, empty bus

    Returns:
        the Bus
    """
    global bus
    bus = Bus()
    context['initialized'] = False
    this = sys.modules[__name__]
    rclpy = types.ModuleType('rclpy')
    for name in ['init', 'ok', 'shutdown', 'create_node', 'spin_once']:
        setattr(rclpy, name, getattr(this, name))
    rclpy.node = types.ModuleType('rclpy.node')
    rclpy.node.Node = Node
    rclpy.executors = types.ModuleType('rclpy.executors')
    rclpy.executors.SingleThreadedExecutor = SingleThreadedExecutor
    modules = {'rclpy': rclpy, 'rclpy.node': rclpy.node, 'rclpy.executors': rclpy.executors}
    for (typeName, messageClass) in messageClasses.items():
        package = typeName.split('/')[0]
        if package not in modules:
            modules[package] = types.ModuleType(package)
            modules[package].msg = types.ModuleType(package + '.msg')
            modules[package + '.msg'] = modules[package].msg
        setattr(modules[package].msg, messageClass.__name__, messageClass)
    sys.modules.update(modules)
    return bus


def Uninstall():
    """remove the modules of Install from sys.modules"""
    for name in list(sys.modules):
        if name.split('.')[0] in packageNames:
            del sys.modules[name]
