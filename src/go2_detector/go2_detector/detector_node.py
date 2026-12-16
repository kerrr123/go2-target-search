"""感知层节点：图像话题 -> 开放词汇检测 -> go2_interfaces/Target。

为什么单独一个进程
------------------
CPU 上单帧推理 2–3 s，Python 侧还会长期占住 GIL。如果和推流/控制节点同进程，
rclpy 执行器会被饿死（实测：`frames` 卡住不动、`age_ms` 一路涨到 26 s）。
所以这里只做感知，且后端可替换（见 backends.py）。

过滤规则来自阶段 1 在真实数据上标定的结果：
    conf >= 0.35          真 0.49 / 假最高 0.19，中间取 0.35
    框高占比 6%–60%        真 33%；假的 68%、56%、2.9%
    长宽比 0.2–3           真 0.32–0.38
再加「连续 N 帧同位置」确认，抑制偶发误检。

稳定性（现场抖动修复）：
- 词表去重：/target_query 解析后的词表与当前生效词表（忽略大小写/空白/中英文
  逗号）相同 → 不调用 backend.set_classes、不重置候选/命中/丢帧计数，检测连续；
  只有词表真的变化或清空时才重建。
- 丢失确认 lost_frames + lost_hold_sec：连续 N 个推理帧没有通过过滤的候选，
  且距最近一次命中至少 lost_hold_sec 秒（>0 时），才清空 _cand（valid 才变
  false）；中间各帧继续沿用最后候选。wsl_stack 保持 lost_frames=5 并加
  lost_hold_sec=1.0（~1s 无命中才 LOST，不依赖推理帧率波动）。
- 续检迟滞 conf_hyst：已有候选（hold）时，与它同类、IoU>=iou_min 的框用
  conf_min-conf_hyst 的续检下限；新候选仍必须 >= conf_min。默认 0.0 关闭，
  wsl_stack 设 0.05（conf_min 仍为 0.25，首次门槛不降），用于吸收贴近阈值的
  分数抖动；不改变 h_min/h_max/ar_min/ar_max 几何过滤。
"""

import importlib.util
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from go2_interfaces.msg import Target

from .backends import make_backend

# 跨机传输时必须走压缩流：原始 640x480 bgr8 @30fps = 27 MB/s，JPEG 只有 ~0.6 MB/s
cv2.setNumThreads(1)


def as_bool(value):
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on', 'y')


def iou(a, b):
    ax1, ay1, ax2, ay2 = a[:4]
    bx1, by1, bx2, by2 = b[:4]
    ix1, iy1 = max(ax1, bx1), max(ay1, by1)
    ix2, iy2 = min(ax2, bx2), min(ay2, by2)
    iw, ih = max(0.0, ix2 - ix1), max(0.0, iy2 - iy1)
    inter = iw * ih
    if inter <= 0.0:
        return 0.0
    union = ((ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter)
    return inter / union if union > 0.0 else 0.0


def image_qos():
    qos = QoSProfile(depth=1)
    qos.history = HistoryPolicy.KEEP_LAST
    qos.reliability = ReliabilityPolicy.BEST_EFFORT
    return qos


def find_query_state():
    """加载共享词表模块 scripts/query_state.py。

    优先常规 import；安装后的 go2_detector 包不一定带这个文件（setup.py 不在
    本次改动范围），所以再按部署/仓库目录布局查找。找不到返回 None（调用方
    降级为不持久化，只告警不崩溃）。
    """
    try:
        from . import query_state as mod
        return mod
    except ImportError:
        pass
    try:
        import query_state as mod
        return mod
    except ImportError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    home = os.path.expanduser('~')
    candidates = [
        # 部署布局：wsl_detector.sh 会 cd ~/go2，query_state.py 与 search_manager.py 同目录
        os.path.join(home, 'go2', 'query_state.py'),
        os.path.join(home, 'go2', 'scripts', 'query_state.py'),
        os.path.join(os.getcwd(), 'query_state.py'),
        os.path.join(os.getcwd(), 'scripts', 'query_state.py'),
        # 仓库源码布局：<repo>/src/go2_detector/go2_detector/detector_node.py
        os.path.join(here, '..', '..', '..', 'scripts', 'query_state.py'),
    ]
    for path in candidates:
        path = os.path.abspath(path)
        if not os.path.isfile(path):
            continue
        try:
            spec = importlib.util.spec_from_file_location('query_state', path)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod
        except Exception:                        # noqa: BLE001
            continue
    return None


def pending_classes_from_file(qstate, query_file, log=None):
    """启动恢复：从共享词表文件得到待应用词表。

    返回非空列表，或 None（文件不存在/空文件/空模块 = 没有要恢复的词表）。
    只是“待应用”（由 _infer_loop 在 backend 就绪后应用），不在这里切后端。
    """
    if qstate is None:
        return None
    text = qstate.load(query_file, log=log)
    parts = qstate.parse_classes(text)
    if text and not parts and log is not None:
        log('词表文件 %s 内容无法解析为词表: %r' % (query_file, text))
    return parts or None


class Detector(Node):
    def __init__(self):
        # C-04：安全相关节点关闭 rclpy 参数服务（参数仍来自 launch/CLI）
        super().__init__('go2_detector', start_parameter_services=False)

        self.image_topic = str(self.declare_parameter(
            'image_topic', '/d435i/color/image_raw').value)
        self.compressed = as_bool(self.declare_parameter('compressed', False).value)
        self.output_topic = str(self.declare_parameter(
            'output_topic', '/target/state').value)
        self.frame_id = str(self.declare_parameter(
            'frame_id', 'camera_color_optical_frame').value)

        self.backend_name = str(self.declare_parameter('backend', 'ultralytics').value)
        self.weights = str(self.declare_parameter('weights', 'yolov8s-worldv2.pt').value)
        self._initial_classes = [c.strip() for c in str(self.declare_parameter(
            'classes', 'black cup,white cup').value).split(',') if c.strip()]
        # 激活词表冷启动为空：未收到 /target_query 指令前不检测、valid 恒 false。
        # _initial_classes 只用于初始化 YOLO-World 后端（模型需要非空词表）。
        self.classes = []
        self.conf = float(self.declare_parameter('conf', 0.2).value)
        self.imgsz = int(self.declare_parameter('imgsz', 416).value)
        self.infer_period = float(self.declare_parameter('infer_period', 0.0).value)

        self.conf_min = float(self.declare_parameter('conf_min', 0.35).value)
        # 续检迟滞回差：已有候选的同位同类框可用 conf_min-conf_hyst 续检；
        # 0.0 = 关闭（旧行为，任何候选都必须 >= conf_min）。不会降低新候选门槛。
        self.conf_hyst = max(0.0, float(
            self.declare_parameter('conf_hyst', 0.0).value))
        self.h_min = float(self.declare_parameter('h_min', 0.06).value)
        self.h_max = float(self.declare_parameter('h_max', 0.60).value)
        self.ar_min = float(self.declare_parameter('ar_min', 0.2).value)
        self.ar_max = float(self.declare_parameter('ar_max', 3.0).value)

        self.stable_frames = max(int(self.declare_parameter('stable_frames', 3).value), 1)
        self.iou_min = float(self.declare_parameter('iou_min', 0.3).value)
        self.lost_frames = max(int(self.declare_parameter('lost_frames', 3).value), 1)
        # 丢失确认的时间下限（秒）：0.0=仅按 lost_frames 帧数（旧行为）；>0 时
        # 还要求距最近一次命中 >= lost_hold_sec 才清候选（帧率/推理卡顿下更稳）
        self.lost_hold_sec = max(0.0, float(
            self.declare_parameter('lost_hold_sec', 0.0).value))

        # ---- 单目距离估算：d = focal_py * target_height_m / box_height_px ----
        # focal_py 来自 D435i 内参（640x480 时 fy=605.31；1280x720 时 907.97）
        # target_height_m 是目标的真实高度，马克杯约 9.5 cm
        self.focal_py = float(self.declare_parameter('focal_py', 605.31).value)
        self.target_height_m = float(
            self.declare_parameter('target_height_m', 0.095).value)
        self.distance_max_m = float(
            self.declare_parameter('distance_max_m', 5.0).value)

        self.publish_rate = float(self.declare_parameter('publish_rate', 10.0).value)
        self.log_every_s = float(self.declare_parameter('log_every_s', 5.0).value)

        # ---- 动态词表：订阅 /target_query（std_msgs/String，逗号分隔）----
        # 语音/键盘解析出目标词后发到这里，检测节点运行时换词表，不用重启。
        self.query_topic = str(self.declare_parameter(
            'query_topic', '/target_query').value)
        # ---- 词表持久化：与 search_manager 共享同一个文件 ----
        # 收到 /target_query 就原子写入；启动时读回作为待应用词表（backend
        # 加载线程可能还没就绪，所以走 _pending_classes，由 _infer_loop 应用）。
        self._qstate = find_query_state()
        q_default = (self._qstate.DEFAULT_QUERY_FILE
                     if self._qstate is not None else '~/go2/target_query.txt')
        raw_query_file = self.declare_parameter('query_file', q_default).value
        if self._qstate is not None:
            # C-04：query_file 必须位于允许目录内，否则 warn 并回退默认
            self.query_file = self._qstate.resolve_query_file(
                raw_query_file, log=self.get_logger().warn)
        else:
            self.query_file = os.path.expanduser(str(raw_query_file))
        self._pending_classes = None

        self._lock = threading.Lock()
        self._raw = None
        self._raw_seq = 0
        self._done_seq = -1
        self._stop = threading.Event()

        self._w = 0
        self._h = 0
        self._frame_n = 0
        self._infer_ms = 0.0
        self._raw_boxes = 0      # 过滤前的原始框数，用来区分「没检测到」和「被过滤掉」
        self._cand = None        # 最近一次通过几何/阈值过滤的候选
        self._hit = 0
        self._miss = 0
        self._dets_t = 0.0
        self._was_valid = False

        if self.compressed:
            self.create_subscription(CompressedImage, self.image_topic,
                                     self._on_compressed, image_qos())
        else:
            self.create_subscription(Image, self.image_topic,
                                     self._on_image, image_qos())
        self.pub = self.create_publisher(Target, self.output_topic, 10)
        self.create_timer(1.0 / max(self.publish_rate, 1.0), self._publish)
        self.create_timer(self.log_every_s, self._log)
        self.create_subscription(String, self.query_topic, self._on_query, 10)

        # 启动恢复：放在订阅建好之后——之后到达的新 /target_query 会覆盖恢复值，
        # 避免读到旧文件后又被更早的旧消息盖回去。恢复只改 _pending_classes，
        # 不置 self.classes，因此 backend 就绪前 _publish 的 valid 恒为 false。
        self._restore_pending_classes()

        # 后端加载会阻塞十几秒（import torch + CLIP），放到线程里让节点先起来
        threading.Thread(target=self._start_backend,
                         name='backend-init', daemon=True).start()

        self.get_logger().info(
            'go2_detector: %s -> %s  backend=%s  restored=%s (等 /target_query 注入; boot=%s)  '
            'stable=%d lost_frames=%d lost_hold_sec=%.2f conf_min=%.2f conf_hyst=%.2f'
            % (self.image_topic, self.output_topic, self.backend_name,
               self._pending_classes or [], self._initial_classes,
               self.stable_frames, self.lost_frames, self.lost_hold_sec,
               self.conf_min, self.conf_hyst))

    # ---------------------------------------------------------------- backend
    def _restore_pending_classes(self):
        """启动时从共享词表文件恢复待应用词表（只恢复，不触发推理/发布）。

        恢复值仅放进 _pending_classes：self.classes 保持空，valid 恒 false，
        等 _infer_loop 在 backend 就绪后调用 set_classes 才真正启用检测。
        """
        if self._qstate is None:
            self.get_logger().warn(
                '找不到 query_state.py（部署时放到 ~/go2/ 或 PYTHONPATH）：'
                '词表不做持久化，重启后不会自动对齐')
            return
        restored = pending_classes_from_file(
            self._qstate, self.query_file, log=self.get_logger().warn)
        if restored:
            self._pending_classes = restored
            self.get_logger().info(
                '从 %s 恢复目标词表: %s（backend 就绪后应用）'
                % (self.query_file, restored))

    def _start_backend(self):
        try:
            self.get_logger().info('loading backend %s (%s)'
                                   % (self.backend_name, self.weights))
            t0 = time.perf_counter()
            self._backend = make_backend(
                self.backend_name, weights=self.weights,
                classes=self._initial_classes or ['object'],
                conf=self.conf, imgsz=self.imgsz)
            self.get_logger().info('backend ready in %.1f s'
                                   % (time.perf_counter() - t0))
        except Exception as exc:
            self.get_logger().error('backend failed: %s' % exc)
            return
        threading.Thread(target=self._infer_loop, name='infer', daemon=True).start()

    # ------------------------------------------------------------- ros input
    def _on_image(self, msg):
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        self._store(img)

    def _on_compressed(self, msg):
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)      # BGR
        if img is None:
            return
        self._store(img)

    def _store(self, img):
        with self._lock:
            self._raw = img.copy()
            self._raw_seq += 1
            self._frame_n += 1
            self._w = int(img.shape[1])
            self._h = int(img.shape[0])

    # ------------------------------------------------------------ 动态词表
    def _on_query(self, msg):
        """语音/键盘解析后的词表，逗号分隔。例如 'red cup,red mug'。

        空字符串 = 清除词表（停止检测，valid 恒为 false）。
        同时原子写入共享词表文件（空串写空文件），供 search_manager 重启后对齐；
        写文件失败只告警，不影响本次内存中的切换。
        """
        if self._qstate is not None:
            text = self._qstate.normalize(msg.data)
            parts = self._qstate.parse_classes(text)
            self._qstate.save(self.query_file, text,
                              log=self.get_logger().warn)
        else:
            text = msg.data.replace('，', ',')
            parts = [c.strip() for c in text.split(',') if c.strip()]
        with self._lock:
            # 总是暂存最新词表（覆盖未应用的旧 pending），由推理线程统一应用：
            # 若与当前生效词表规范化后相同，_apply_pending_classes 会跳过
            # set_classes 且不碰候选/命中/丢帧计数，检测保持连续；这样即使
            # 消息在 set_classes 进行中到达也不会丢，最新词表始终胜出。
            self._pending_classes = parts          # [] = 清除
        self.get_logger().info(
            '收到目标词表: %s' % (parts if parts else '(清除)'))

    @staticmethod
    def _norm_class_key(classes):
        """词表规范化键：忽略首尾/内部多余空白与大小写；保留顺序与去重语义。

        中英文逗号已在解析阶段统一处理。返回 tuple 便于与 list 比较。
        """
        out = []
        for c in classes or []:
            text = ' '.join(str(c).split())
            if text:
                out.append(text.lower())
        return tuple(out)

    def _apply_pending_classes(self, pending):
        """应用待生效词表，返回是否真正发生了切换/清除。

        - 与当前生效 self.classes 规范化后相同（含空对空）→ 不调用
          backend.set_classes、不碰 _cand/_hit/_miss，检测连续（不闪断）；
        - 空词表且旧词表非空 → 清 classes 与跟踪状态；
        - 词表确实变化 → set_classes 成功后才切换并重置候选/计数。
        """
        pending = list(pending) if pending else []
        pending_key = self._norm_class_key(pending)
        with self._lock:
            same = pending_key == self._norm_class_key(self.classes)
        if same:
            self.get_logger().info(
                '词表未变化（%s），保持检测连续（不调用 set_classes、不重置候选/命中）'
                % (pending if pending else '(空)'))
            return False
        if not pending:
            # 清除词表：停止检测（valid 会一直是 false）
            with self._lock:
                self.classes = []
                self._cand = None
                self._hit = 0
                self._miss = 0
            self.get_logger().info('词表已清除（停止检测）')
            return True
        try:
            self._backend.set_classes(pending)
        except Exception as exc:                 # noqa: BLE001
            self.get_logger().error('切换词表失败: %s' % exc)
            return False
        with self._lock:
            self.classes = list(pending)
            self._cand = None      # 词表变了，旧的候选/连续计数作废
            self._hit = 0
            self._miss = 0
        self.get_logger().info('词表已切换: %s' % pending)
        return True

    # ------------------------------------------------------------ inference
    def _pick(self, dets, w, h, hold=None):
        """按标定出来的规则挑唯一候选。

        hold：当前已锁定的候选（_cand）。conf_hyst>0 时，与 hold 同类且
        IoU>=iou_min 的框可用 conf_min-conf_hyst 的续检下限；新候选（无
        hold 或位置/类别不匹配）仍必须 >= conf_min，几何过滤完全不变。
        """
        base = self.conf_min
        hyst = self.conf_hyst
        hold_box = None
        hold_label = None
        track_min = base
        if hold is not None and hyst > 0.0:
            hold_box = tuple(hold[:4])
            hold_label = hold[4]
            track_min = max(0.0, base - hyst)
        best = None
        for x1, y1, x2, y2, label, score in dets:
            bw, bh = x2 - x1, y2 - y1
            if bw <= 0 or bh <= 0:
                continue
            if not (self.h_min <= bh / h <= self.h_max):
                continue
            if not (self.ar_min <= bw / bh <= self.ar_max):
                continue
            threshold = base
            if (hold_box is not None and label == hold_label
                    and score < base and score >= track_min
                    and iou((x1, y1, x2, y2), hold_box) >= self.iou_min):
                threshold = track_min
            if score < threshold:
                continue
            if best is None or score > best[5]:
                best = (x1, y1, x2, y2, label, score)
        return best

    def _update(self, cand):
        with self._lock:
            if cand is None:
                self._miss += 1
                now = time.monotonic()
                # 丢失需同时满足：连续丢检帧数 >= lost_frames，且（若配置了
                # lost_hold_sec>0）距最近一次候选更新 >= lost_hold_sec。
                # 在清候选前，_publish 继续沿用最后候选/坐标保持 valid。
                held_enough = (
                    self.lost_hold_sec <= 0.0
                    or (now - self._dets_t) >= self.lost_hold_sec)
                if self._miss >= self.lost_frames and held_enough:
                    self._hit = 0
                    self._cand = None
                return
            self._miss = 0
            if self._cand is not None and iou(cand, self._cand) >= self.iou_min:
                self._hit += 1
            else:
                self._hit = 1
            self._cand = cand
            self._dets_t = time.monotonic()

    def _infer_loop(self):
        try:
            import torch
            torch.set_num_threads(1)      # 多线程反而加剧 GIL 争抢
        except Exception:
            pass

        while not self._stop.is_set() and rclpy.ok():
            with self._lock:
                img = self._raw
                seq = self._raw_seq
                pending = self._pending_classes
                self._pending_classes = None
            if pending is not None:
                self._apply_pending_classes(pending)
            if not self.classes:
                # 没有词表 → 不检测（_publish 会发 valid=false）
                time.sleep(0.05)
                continue
            if img is None or seq == self._done_seq:
                time.sleep(0.02)
                continue

            t0 = time.perf_counter()
            try:
                dets = self._backend.detect(img)
            except Exception as exc:
                self.get_logger().error('detect failed: %s' % exc)
                time.sleep(0.5)
                continue
            ms = (time.perf_counter() - t0) * 1000.0
            self._done_seq = seq

            with self._lock:
                hold = self._cand
            self._update(self._pick(dets, img.shape[1], img.shape[0], hold))
            with self._lock:
                self._infer_ms = ms
                self._raw_boxes = len(dets)

            if self.infer_period > 0.0:
                rest = self.infer_period - ms / 1000.0
                if rest > 0:
                    time.sleep(rest)

    # ------------------------------------------------------------- ros output
    # ---------------------------------------------------------------- 测距
    def _estimate_distance(self, box_h_px):
        """单目测距：d = fy × H_real / h_px。

        前提假设：目标高度已知（马克杯 9.5 cm）。误差主要来自
          - 目标实际尺寸与假设不符（换一个更高的杯子就偏）
          - 框高抖动（检测框不稳定时 h_px 会有 ±5% 波动）
        实测精度约 ±15%，够做"进入 0.6–0.8 m 就停"，不够做精确对接。
        后面要更准就换 D435i 深度。
        """
        if self.focal_py <= 0.0 or self.target_height_m <= 0.0:
            return 0.0
        if box_h_px <= 1.0:
            return 0.0
        d = self.focal_py * self.target_height_m / float(box_h_px)
        return float(min(d, self.distance_max_m))

    # ---------------------------------------------------------------- 发布
    def _publish(self):
        msg = Target()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.distance_m = 0.0

        with self._lock:
            cand = self._cand
            hit = self._hit
            w, h = self._w, self._h
            frame_n = self._frame_n
            active = bool(self.classes)

        msg.img_width = int(w)
        msg.img_height = int(h)

        valid = (active and cand is not None
                 and hit >= self.stable_frames and w > 0)
        if valid:
            x1, y1, x2, y2, label, score = cand
            msg.valid = True
            msg.label = label
            msg.score = float(score)
            msg.x1, msg.y1, msg.x2, msg.y2 = int(x1), int(y1), int(x2), int(y2)
            msg.dx_px = float((x1 + x2) / 2.0 - w / 2.0)
            msg.dy_px = float((y1 + y2) / 2.0 - h / 2.0)
            msg.distance_m = self._estimate_distance(y2 - y1)
            msg.state = Target.STATE_TRACK
        else:
            msg.valid = False
            msg.state = Target.STATE_SEARCH

        self.pub.publish(msg)

        if valid != self._was_valid:
            self.get_logger().info(
                'target %s%s' % ('FOUND' if valid else 'LOST',
                                 '' if not valid else
                                 ' (%s %.2f  dx=%+.0f px)' % (
                                     msg.label, msg.score, msg.dx_px)))
            self._was_valid = valid

    def _log(self):
        with self._lock:
            cand, hit, frame_n = self._cand, self._hit, self._frame_n
            infer_ms = self._infer_ms
            raw = self._raw_boxes
        self.get_logger().info(
            'frames=%d  infer=%.0f ms  raw=%d  hit=%d  cand=%s'
            % (frame_n, infer_ms, raw, hit,
               'none' if cand is None else '%s %.2f' % (cand[4], cand[5])))

    def shutdown(self):
        self._stop.set()
        backend = getattr(self, '_backend', None)
        if backend is not None:
            try:
                backend.close()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Detector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().error('go2_detector failed: %s' % exc)
        else:
            print('go2_detector failed to start: %s' % exc)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
