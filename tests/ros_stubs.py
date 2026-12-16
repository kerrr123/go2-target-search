"""纯本地 ROS 2 stub 与测试工具。

设计目标（对应任务约束）：
- 不 import 真实 rclpy、不创建 Node / participant、不占 DDS 话题、不 spin；
- 不加载真实检测后端（YOLO / torch）；
- 不读写仓库内业务文件（航点文件由测试指向临时目录）；
- 时间全部用 FakeClock 驱动，测试确定性、无真实等待。

被测的仍是仓库里的真实生产模块（按文件路径加载），只是把 rclpy 及消息类型
替换成这里的最小替身。
"""

import importlib.util
import math
import sys
import threading as _threading
import types
from pathlib import Path
from types import SimpleNamespace

sys.dont_write_bytecode = True   # 不在 scripts/ 等生产目录生成 __pycache__

TESTS_DIR = Path(__file__).resolve().parent
REPO_ROOT = TESTS_DIR.parent


# ---------------------------------------------------------------- 假时钟
class FakeClock:
    """单调递增的假时钟；sleep 也会推进时间并记录调用。"""

    def __init__(self, start=1000.0):
        self.t = float(start)
        self.sleep_calls = []

    def monotonic(self):
        return self.t

    def perf_counter(self):
        return self.t

    def sleep(self, seconds):
        self.sleep_calls.append(seconds)
        self.t += float(seconds)

    def advance(self, seconds):
        self.t += float(seconds)

    def wall_time(self):
        """epoch 秒替身；与单调时钟一起推进，测试可精确断言 started_at。"""
        return self.t

    @property
    def time(self):
        """可直接赋给生产模块的 `time` 全局变量。"""
        return SimpleNamespace(
            monotonic=self.monotonic,
            perf_counter=self.perf_counter,
            sleep=self.sleep,
            time=self.wall_time,
        )


class OkSequence:
    """rclpy.ok() 的序列替身：依次返回给定值，用完后返回 default。"""

    def __init__(self, values, default=False):
        self.values = list(values)
        self.default = default

    def __call__(self):
        if self.values:
            return self.values.pop(0)
        return self.default


# ---------------------------------------------------------------- 消息替身
class Header:
    def __init__(self):
        self.frame_id = ''
        self.stamp = None


class Point:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class Quaternion:
    def __init__(self, x=0.0, y=0.0, z=0.0, w=1.0):
        self.x = x
        self.y = y
        self.z = z
        self.w = w


class Pose:
    def __init__(self):
        self.position = Point()
        self.orientation = Quaternion()


class PoseStamped:
    def __init__(self):
        self.header = Header()
        self.pose = Pose()


class PoseWithCovariance:
    def __init__(self):
        self.pose = Pose()
        self.covariance = [0.0] * 36


class PoseWithCovarianceStamped:
    def __init__(self):
        self.header = Header()
        self.pose = PoseWithCovariance()


class Vector3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class Twist:
    def __init__(self):
        self.linear = Vector3()
        self.angular = Vector3()


class String:
    def __init__(self, data=''):
        self.data = data


class Bool:
    def __init__(self, data=False):
        self.data = bool(data)


class Empty:
    pass


class Target:
    STATE_UNKNOWN = 0
    STATE_SEARCH = 1
    STATE_TRACK = 2

    def __init__(self, **kwargs):
        self.header = Header()
        self.valid = False
        self.label = ''
        self.score = 0.0
        self.distance_m = 0.0
        self.img_width = 0
        self.img_height = 0
        self.x1 = 0
        self.y1 = 0
        self.x2 = 0
        self.y2 = 0
        self.dx_px = 0.0
        self.dy_px = 0.0
        self.state = self.STATE_SEARCH
        for key, value in kwargs.items():
            setattr(self, key, value)


class GoalStatus:
    STATUS_UNKNOWN = 0
    STATUS_ACCEPTED = 1
    STATUS_EXECUTING = 2
    STATUS_CANCELING = 3
    STATUS_SUCCEEDED = 4
    STATUS_CANCELED = 5
    STATUS_ABORTED = 6


class FakeImage:
    """sensor_msgs/Image、CompressedImage 的占位类型（测试不构造图像）。"""

    def __init__(self, **kwargs):
        self.header = Header()
        for key, value in kwargs.items():
            setattr(self, key, value)


class FakePath:
    """nav_msgs/Path 的最小替身（web 后端 _on_plan 用）。"""

    def __init__(self):
        self.header = Header()
        self.poses = []


# ---------------------------------------------------------------- action 动作
class ComputePathToPoseGoal:
    def __init__(self):
        self.start = None
        self.goal = None
        self.use_start = False


class NavigateToPoseGoal:
    def __init__(self):
        self.pose = None


class ComputePathToPose:
    Goal = ComputePathToPoseGoal


class NavigateToPose:
    Goal = NavigateToPoseGoal


# ---------------------------------------------------------------- 假 future/handle
class FakeFuture:
    """rclpy Future 的最小替身：complete/fail 时同步触发已注册回调。"""

    def __init__(self):
        self._callbacks = []
        self._done = False
        self._result = None
        self._exception = None

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def complete(self, result):
        self._result = result
        self._done = True
        for callback in list(self._callbacks):
            callback(self)

    def fail(self, exception):
        self._exception = exception
        self._done = True
        for callback in list(self._callbacks):
            callback(self)

    def result(self):
        if self._exception is not None:
            raise self._exception
        return self._result

    def is_done(self):
        return self._done


class FakeGoalHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result_future = FakeFuture()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return FakeFuture()


class FakeActionClient:
    def __init__(self, node, action_type, action_name):
        self.node = node
        self.action_type = action_type
        self.action_name = action_name
        self.wait_default = True
        self.wait_results = []
        self.wait_calls = []
        self.sent_goals = []
        self.futures = []

    def wait_for_server(self, timeout_sec=None):
        self.wait_calls.append(timeout_sec)
        if self.wait_results:
            return bool(self.wait_results.pop(0))
        return bool(self.wait_default)

    def send_goal_async(self, goal):
        self.sent_goals.append(goal)
        future = FakeFuture()
        self.futures.append(future)
        return future


# ---------------------------------------------------------------- 假节点基础设施
class FakeLogger:
    def __init__(self):
        self.records = []

    def _record(self, level, msg):
        self.records.append((level, msg))

    def info(self, msg):
        self._record('info', msg)

    def warn(self, msg):
        self._record('warn', msg)

    def warning(self, msg):
        self._record('warning', msg)

    def error(self, msg):
        self._record('error', msg)

    def debug(self, msg):
        self._record('debug', msg)


class FakePublisher:
    def __init__(self, msg_type, topic):
        self.msg_type = msg_type
        self.topic = topic
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class FakeRosTime:
    def __init__(self, seconds=0.0):
        self.seconds = float(seconds)

    def to_msg(self):
        sec = int(self.seconds)
        return SimpleNamespace(sec=sec, nanosec=int((self.seconds - sec) * 1e9))


class FakeRosClock:
    def now(self):
        return FakeRosTime(0.0)


class FakeQoSProfile:
    def __init__(self, depth=10, **kwargs):
        self.depth = depth
        self.history = None
        self.reliability = None
        for key, value in kwargs.items():
            setattr(self, key, value)


class FakeNodeBase:
    """替代 rclpy.node.Node：不创建 participant，只记录发布器/订阅/定时器。"""

    param_overrides = {}

    def __init__(self, name, **kwargs):
        # 接受 rclpy.node.Node 的构造 kwargs（如 start_parameter_services=False），
        # 并记录以便测试断言安全相关节点确实关闭了参数服务（C-04）。
        self.node_name = name
        self.init_kwargs = dict(kwargs)
        self.start_parameter_services = kwargs.get(
            'start_parameter_services', True)
        self._publishers = {}
        self._subscriptions = {}
        self._timers = []
        self._logger = FakeLogger()
        self._clock = FakeRosClock()

    def declare_parameter(self, name, default=None):
        value = self.param_overrides.get(name, default)
        return SimpleNamespace(value=value)

    def create_publisher(self, msg_type, topic, qos=10):
        pub = FakePublisher(msg_type, topic)
        self._publishers[topic] = pub
        return pub

    def create_subscription(self, msg_type, topic, callback, qos=10):
        self._subscriptions[topic] = callback
        return SimpleNamespace(topic=topic, callback=callback)

    def deliver(self, topic, msg):
        """测试辅助：像收到一条 ROS 消息一样调用已注册的订阅回调。"""
        callback = self._subscriptions.get(topic)
        if callback is None:
            raise KeyError('没有订阅话题 %s' % topic)
        return callback(msg)

    def create_timer(self, period, callback):
        timer = SimpleNamespace(period=period, callback=callback,
                                cancel=lambda: None)
        self._timers.append(timer)
        return timer

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def destroy_node(self):
        pass


class FakeThread:
    """线程替身：记录实例但不执行 target（防止加载后端/跑推理）。"""

    instances = []

    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs
        self.target = kwargs.get('target', args[0] if args else None)
        self.name = kwargs.get('name', '')
        self.daemon = kwargs.get('daemon', False)
        self.started = False
        FakeThread.instances.append(self)

    def start(self):
        self.started = True   # 故意不执行 self.target


# ---------------------------------------------------------------- 安装 sys.modules
_installed = False


def _new_module(name, is_package=False, **attrs):
    module = types.ModuleType(name)
    if is_package:
        module.__path__ = []
    for key, value in attrs.items():
        setattr(module, key, value)
    sys.modules[name] = module
    return module


def _package_with_msg(package_name, **msg_attrs):
    package = _new_module(package_name, is_package=True)
    msg_module = _new_module(package_name + '.msg', **msg_attrs)
    package.msg = msg_module
    return package, msg_module


def install():
    """幂等安装所有 ROS/消息 stub（整个 pytest 进程保持安装状态）。"""
    global _installed
    if _installed:
        return

    # 若真实 rclpy 之前被别的插件导入过，这里整体替换为本进程的测试替身；
    # 本测试套件不依赖真实 rclpy。
    rclpy = _new_module(
        'rclpy', is_package=True,
        init=lambda *a, **k: None,
        shutdown=lambda *a, **k: None,
        spin=lambda *a, **k: None,   # 绝不被调用；测试不 spin
        ok=lambda: True,
    )
    rclpy.node = _new_module('rclpy.node', Node=FakeNodeBase)
    rclpy.action = _new_module('rclpy.action', ActionClient=FakeActionClient)
    rclpy.qos = _new_module(
        'rclpy.qos',
        QoSProfile=FakeQoSProfile,
        HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
        ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=2),
    )

    _new_module('action_msgs', is_package=True)
    action_msg = _new_module('action_msgs.msg', GoalStatus=GoalStatus)
    sys.modules['action_msgs'].msg = action_msg

    _package_with_msg(
        'geometry_msgs',
        PoseStamped=PoseStamped,
        PoseWithCovarianceStamped=PoseWithCovarianceStamped,
        Twist=Twist,
    )

    nav2 = _new_module('nav2_msgs', is_package=True)
    nav2.action = _new_module(
        'nav2_msgs.action',
        ComputePathToPose=ComputePathToPose,
        NavigateToPose=NavigateToPose,
    )

    _package_with_msg('nav_msgs', Path=FakePath)
    _package_with_msg('std_msgs', Bool=Bool, Empty=Empty, String=String)
    _package_with_msg(
        'sensor_msgs',
        Image=FakeImage,
        CompressedImage=FakeImage,
    )
    _package_with_msg('go2_interfaces', Target=Target)

    # _infer_loop 里的 `import torch; torch.set_num_threads(1)` 用替身挡掉，
    # 避免真正加载 torch/模型。
    _new_module('torch', set_num_threads=lambda _n: None)

    _installed = True


# ---------------------------------------------------------------- 参数/开关工具
def set_param_overrides(mapping):
    FakeNodeBase.param_overrides = dict(mapping or {})


def set_rclpy_ok(value):
    rclpy = sys.modules['rclpy']
    if callable(value):
        rclpy.ok = value
    else:
        rclpy.ok = (lambda: bool(value))


def reset_rclpy_ok():
    set_rclpy_ok(True)


def make_pose(x, y, z=0.0, yaw=0.0):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = float(z)
    pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return pose


def make_amcl_pose(x, y, yaw=0.0, frame_id='map'):
    """构造 /amcl_pose 的 PoseWithCovarianceStamped（map 系）。"""
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = frame_id
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return msg


def make_twist(vx=0.0, vy=0.0, wz=0.0):
    twist = Twist()
    twist.linear.x = float(vx)
    twist.linear.y = float(vy)
    twist.angular.z = float(wz)
    return twist


# ---------------------------------------------------------------- 加载生产模块
def load_script_module(module_name, rel_path):
    """按文件路径加载 scripts/ 下的真实模块（不执行 __main__）。"""
    install()
    if module_name in sys.modules:
        return sys.modules[module_name]
    path = REPO_ROOT / rel_path
    spec = importlib.util.spec_from_file_location(module_name, str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


def load_query_state_module():
    """加载真实 scripts/query_state.py 到 sys.modules（名 query_state）。

    search_manager 用 `import query_state`，detector 的 find_query_state 也会
    优先常规 import；测试先加载可避免被测节点找不到共享模块。
    """
    return load_script_module('query_state', 'scripts/query_state.py')


def load_detector_module():
    """加载真实 go2_detector.detector_node；backends 用替身，不加载模型。"""
    install()
    name = 'go2_detector.detector_node'
    if name in sys.modules:
        return sys.modules[name]

    pkg_dir = REPO_ROOT / 'src' / 'go2_detector' / 'go2_detector'
    package = _new_module('go2_detector', is_package=True)
    package.__path__ = [str(pkg_dir)]

    backends = _new_module('go2_detector.backends')

    def _forbidden_make_backend(*args, **kwargs):
        raise AssertionError('测试不应加载真实检测后端 / YOLO 模型')

    backends.make_backend = _forbidden_make_backend
    package.backends = backends

    spec = importlib.util.spec_from_file_location(name, str(pkg_dir / 'detector_node.py'))
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)

    # 构造函数会 `threading.Thread(target=self._start_backend).start()`
    # 与 Lock/Event；这里换成「记录但不执行」的 Thread。
    module.threading = SimpleNamespace(
        Thread=FakeThread,
        Lock=_threading.Lock,
        Event=_threading.Event,
    )
    return module
