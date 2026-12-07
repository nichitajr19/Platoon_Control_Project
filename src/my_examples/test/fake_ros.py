"""A minimal fake of rclpy and the message packages, to run the MPC nodes offline.

Import this module BEFORE the node scripts. Every publisher keeps what it published in
FakeNode.published[topic]; deliver(topic, msg) calls the subscriptions of a topic.
Not a ROS simulation: no executor, no QoS, timers are only recorded (call the callbacks).
"""
import sys
import types


class _Param:
    def __init__(self, value):
        self.value = value


class _Logger:
    def __init__(self, lines):
        self.lines = lines

    def _log(self, level, text, **_kw):
        self.lines.append((level, text))

    def info(self, text, **kw):
        self._log('info', text, **kw)

    def warn(self, text, **kw):
        self._log('warn', text, **kw)

    warning = warn

    def error(self, text, **kw):
        self._log('error', text, **kw)


class _Pub:
    def __init__(self, node, topic):
        self.node, self.topic = node, topic

    def publish(self, msg):
        self.node.published.setdefault(self.topic, []).append(msg)


class FakeNode:
    overrides = {}          # parameter values for the next node created
    subs = {}               # topic -> [callbacks], shared by all the fake nodes

    def __init__(self, name, **_kw):
        self.name = name
        self.params = {}
        self.published = {}
        self.timers = []
        self.log_lines = []
        self._logger = _Logger(self.log_lines)

    def declare_parameter(self, name, default=None):
        value = FakeNode.overrides.get(name, default)
        self.params[name] = value
        return _Param(value)

    def get_parameter(self, name):
        return _Param(self.params[name])

    def create_subscription(self, _type, topic, cb, _qos):
        FakeNode.subs.setdefault(topic, []).append(cb)

    def create_publisher(self, _type, topic, _qos):
        return _Pub(self, topic)

    def create_timer(self, period, cb):
        self.timers.append((period, cb))

    def create_service(self, *_a, **_kw):
        return None

    def get_logger(self):
        return self._logger

    def destroy_node(self):
        pass


def deliver(topic, msg):
    for cb in FakeNode.subs.get(topic, []):
        cb(msg)


class _Msg:
    def __init__(self, data=None):
        self.data = data


def install():
    """Put the fake modules in sys.modules."""
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda *a, **k: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: None
    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = FakeNode
    util = types.ModuleType('rclpy.utilities')
    util.remove_ros_args = lambda args=None: list(args or sys.argv)
    std = types.ModuleType('std_msgs')
    std_msg = types.ModuleType('std_msgs.msg')
    for name in ('Bool', 'Empty', 'Float32', 'String', 'Float32MultiArray'):
        setattr(std_msg, name, type(name, (_Msg,), {}))
    mods = {'rclpy': rclpy, 'rclpy.node': node_mod, 'rclpy.utilities': util,
            'std_msgs': std, 'std_msgs.msg': std_msg}

    class _Any(types.ModuleType):
        def __getattr__(self, n):
            if n.startswith('__'):
                raise AttributeError(n)
            return type(n, (), {})
    for m in ('rclpy.qos', 'rclpy.executors', 'rclpy.time', 'rclpy.duration', 'std_srvs',
              'std_srvs.srv', 'geometry_msgs', 'geometry_msgs.msg', 'nav_msgs', 'nav_msgs.msg',
              'tf2_ros', 'tf2_geometry_msgs'):
        mods[m] = _Any(m)
    sys.modules.update(mods)
    return std_msg
