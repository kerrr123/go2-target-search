"""detector_node 回归测试（纯本地 stub，不加载 YOLO/torch、不跑推理、不建 ROS 节点）。

覆盖：
- 冷启动 classes=[]（_initial_classes 只用于初始化后端），valid 恒 false；
- /target_query 非空启用、空清除；词表应用逻辑（_infer_loop 的词表切换段落）；
- _publish 的 valid 还要求 classes 非空，以及候选/连续帧/图像宽度条件。
"""

import os
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402


class FakeBackend:
    def __init__(self):
        self.set_classes_calls = []
        self.detect_calls = []
        self.closed = False

    def set_classes(self, classes):
        self.set_classes_calls.append(list(classes))

    def detect(self, img):
        self.detect_calls.append(img)
        return []

    def close(self):
        self.closed = True


class DetectorTestBase(unittest.TestCase):
    CAND = (10.0, 10.0, 60.0, 220.0, 'cup', 0.9)

    def setUp(self):
        stubs.install()
        stubs.reset_rclpy_ok()
        stubs.FakeThread.instances.clear()
        self.tmpdir = tempfile.mkdtemp(prefix='go2_detector_test_')
        self.addCleanup(shutil.rmtree, self.tmpdir, True)
        stubs.set_param_overrides({
            # 词表文件指向临时目录，不读写真实 ~/go2/target_query.txt
            'query_file': os.path.join(self.tmpdir, 'target_query.txt'),
        })
        self.addCleanup(stubs.set_param_overrides, {})
        self.addCleanup(stubs.reset_rclpy_ok)
        self.clock = stubs.FakeClock()
        # 预加载共享词表模块，保证路径校验走真实 query_state.resolve_query_file
        self.qstate = stubs.load_query_state_module()
        self.mod = stubs.load_detector_module()
        self.mod.time = self.clock.time
        self.det = self.make_detector()

    def make_detector(self, **overrides):
        params = {'query_file': os.path.join(self.tmpdir, 'target_query.txt')}
        params.update(overrides)
        stubs.set_param_overrides(params)
        try:
            det = self.mod.Detector()
        finally:
            stubs.set_param_overrides({
                'query_file': os.path.join(self.tmpdir, 'target_query.txt'),
            })
        self.det = det
        return det

    def seed_detection(self, det):
        det._w = 640
        det._h = 480
        det._frame_n = 1
        det._cand = self.CAND
        det._hit = det.stable_frames

    def last_target(self, det):
        self.assertTrue(det.pub.messages, '没有发布 Target')
        return det.pub.messages[-1]


class DetectorTests(DetectorTestBase):
    def test_cold_start_classes_empty_and_valid_false(self):
        det = self.det
        self.assertEqual(det.classes, [])
        self.assertEqual(det._initial_classes, ['black cup', 'white cup'],
                         '默认参数只用于初始化后端，不注入激活词表')
        self.assertIsNone(det._pending_classes)
        self.assertFalse(hasattr(det, '_backend'),
                         '构造时不应同步加载后端')

        # 构造只创建了一个「后端初始化线程」，且 FakeThread 不执行 target
        self.assertEqual(len(stubs.FakeThread.instances), 1)
        thread = stubs.FakeThread.instances[0]
        self.assertTrue(thread.started)
        self.assertEqual(thread.target, det._start_backend)

        det._publish()
        msg = self.last_target(det)
        self.assertFalse(msg.valid)
        self.assertEqual(msg.state, stubs.Target.STATE_SEARCH)

        # 即使有候选并满足连续帧条件，词表为空时 valid 仍为 false
        self.seed_detection(det)
        det._publish()
        msg = self.last_target(det)
        self.assertFalse(msg.valid)
        self.assertEqual(msg.state, stubs.Target.STATE_SEARCH)
        self.assertEqual(msg.distance_m, 0.0)

    def test_on_query_parses_commas_and_stages_classes(self):
        det = self.det
        det._on_query(stubs.String(data='red cup, red mug'))
        self.assertEqual(det._pending_classes, ['red cup', 'red mug'])
        self.assertEqual(det.classes, [],
                         '只暂存 pending，等推理线程统一应用')

        det._on_query(stubs.String(data=' 红杯 ，蓝杯 ,, '))
        self.assertEqual(det._pending_classes, ['红杯', '蓝杯'])

        det._on_query(stubs.String(data='   '))
        self.assertIsNotNone(det._pending_classes,
                             '空词表要暂存为 []（清除），不能当作无更新')
        self.assertEqual(det._pending_classes, [])

    def test_infer_loop_applies_non_empty_query_and_enables_valid(self):
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        det._on_query(stubs.String(data='cup, bottle'))
        stubs.set_rclpy_ok(stubs.OkSequence([True, False]))
        try:
            det._infer_loop()   # 直接跑一轮词表切换段落，不创建线程
        finally:
            stubs.reset_rclpy_ok()

        self.assertEqual(backend.set_classes_calls, [['cup', 'bottle']])
        self.assertEqual(det.classes, ['cup', 'bottle'])
        self.assertIsNone(det._pending_classes)
        self.assertIsNone(det._cand)
        self.assertEqual(det._hit, 0)
        self.assertEqual(det._miss, 0)
        self.assertEqual(backend.detect_calls, [], '无图像时不应推理')

        self.seed_detection(det)
        det._publish()
        msg = self.last_target(det)
        self.assertTrue(msg.valid)
        self.assertEqual(msg.state, stubs.Target.STATE_TRACK)

    def test_infer_loop_clear_query_clears_classes_and_candidate(self):
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        det.classes = ['cup']
        det._cand = self.CAND
        det._hit = 3
        det._miss = 1
        det._on_query(stubs.String(data=' , ,'))
        self.assertEqual(det._pending_classes, [])

        stubs.set_rclpy_ok(stubs.OkSequence([True, False]))
        try:
            det._infer_loop()
        finally:
            stubs.reset_rclpy_ok()

        self.assertEqual(backend.set_classes_calls, [])
        self.assertEqual(det.classes, [])
        self.assertIsNone(det._cand)
        self.assertEqual(det._hit, 0)
        self.assertEqual(det._miss, 0)
        self.assertEqual(backend.detect_calls, [])

        # 清除后即使残留候选/计数，valid 也必须为 false
        self.seed_detection(det)
        det._publish()
        msg = self.last_target(det)
        self.assertFalse(msg.valid)
        self.assertEqual(msg.state, stubs.Target.STATE_SEARCH)

    def test_publish_valid_when_classes_candidate_and_stable_hits(self):
        det = self.det
        det.classes = ['cup']
        self.seed_detection(det)

        det._publish()
        msg = self.last_target(det)
        self.assertTrue(msg.valid)
        self.assertEqual(msg.state, stubs.Target.STATE_TRACK)
        self.assertEqual(msg.label, 'cup')
        self.assertAlmostEqual(msg.score, 0.9, places=6)
        self.assertEqual((msg.x1, msg.y1, msg.x2, msg.y2), (10, 10, 60, 220))
        self.assertAlmostEqual(msg.dx_px, 35.0 - 320.0, places=6)
        self.assertAlmostEqual(msg.dy_px, 115.0 - 240.0, places=6)
        self.assertEqual(msg.img_width, 640)
        self.assertEqual(msg.img_height, 480)
        self.assertEqual(msg.header.frame_id,
                         'camera_color_optical_frame')
        expected_distance = 605.31 * 0.095 / 210.0
        self.assertAlmostEqual(msg.distance_m, expected_distance, places=6)

    def test_publish_invalid_when_geometry_candidate_or_hits_missing(self):
        det = self.det
        det.classes = ['cup']
        self.seed_detection(det)

        # 连续命中帧数不足
        det._hit = det.stable_frames - 1
        det._publish()
        self.assertFalse(self.last_target(det).valid)
        self.assertEqual(self.last_target(det).state,
                         stubs.Target.STATE_SEARCH)

        # 没有候选
        det._hit = det.stable_frames
        det._cand = None
        det._publish()
        self.assertFalse(self.last_target(det).valid)

        # 图像宽度为 0
        det._cand = self.CAND
        det._w = 0
        det._publish()
        self.assertFalse(self.last_target(det).valid)

        # 词表为空（即使候选/帧数/宽度都满足）
        det._w = 640
        det.classes = []
        det._publish()
        self.assertFalse(self.last_target(det).valid)
        self.assertEqual(self.last_target(det).state,
                         stubs.Target.STATE_SEARCH)

    def test_estimate_distance_caps_and_handles_bad_input(self):
        det = self.det
        self.assertAlmostEqual(
            det._estimate_distance(210), 605.31 * 0.095 / 210.0, places=6)
        self.assertEqual(det._estimate_distance(1.0), 0.0)
        self.assertEqual(det._estimate_distance(0.0), 0.0)
        # 框太矮 → 距离超过 distance_max_m 被截断
        self.assertEqual(det._estimate_distance(2.0), det.distance_max_m)

    # ---------------------------------------------------------- C-04 路径收口
    def test_node_disables_parameter_services(self):
        det = self.det
        self.assertEqual(det.init_kwargs.get('start_parameter_services'), False)
        self.assertFalse(det.start_parameter_services)

    def test_query_file_default_and_allowed_tmp_path(self):
        # 默认（临时目录）路径保持原有持久化语义
        det = self.det
        self.assertEqual(
            det.query_file,
            os.path.realpath(os.path.join(self.tmpdir, 'target_query.txt')))
        det._on_query(stubs.String(data=' red cup '))
        with open(det.query_file, 'r', encoding='utf-8') as f:
            self.assertEqual(f.read(), 'red cup')

        path = os.path.join(self.tmpdir, 'nested', 'q.txt')
        det2 = self.make_detector(query_file=path)
        self.assertEqual(det2.query_file, os.path.realpath(path))
        det2._on_query(stubs.String(data='cup, bottle'))
        with open(path, 'r', encoding='utf-8') as f:
            self.assertEqual(f.read(), 'cup, bottle')

    def test_query_file_outside_allowed_dirs_or_directory_falls_back(self):
        default = os.path.realpath(os.path.expanduser('~/go2/target_query.txt'))
        for bad in ('/etc/passwd', '/tmp',
                    os.path.join(self.tmpdir, '..', '..', 'etc', 'x.txt')):
            with self.subTest(bad=bad):
                det = self.make_detector(query_file=bad)
                self.assertEqual(det.query_file, default)
                warns = [m for lvl, m in det.get_logger().records
                         if lvl in ('warn', 'warning')]
                self.assertTrue(
                    any('query_file' in m and '回退' in m for m in warns),
                    warns)

    # ---------------------------------------------------- 词表去重 / 稳定化
    def run_infer_once(self, det):
        """跑一轮 _infer_loop（无图像，只消费 pending 词表段落）。"""
        stubs.set_rclpy_ok(stubs.OkSequence([True, False]))
        try:
            det._infer_loop()
        finally:
            stubs.reset_rclpy_ok()

    def test_repeated_same_query_does_not_reset_backend_or_tracking(self):
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        # 首次启用词表：确实要 set_classes 一次并重建
        det._on_query(stubs.String(data='cup, bottle'))
        self.assertEqual(det._pending_classes, ['cup', 'bottle'])
        self.run_infer_once(det)
        self.assertEqual(backend.set_classes_calls, [['cup', 'bottle']])
        self.assertEqual(det.classes, ['cup', 'bottle'])
        # 模拟已稳定跟踪：候选/命中/丢帧计数都在
        self.seed_detection(det)
        det._miss = 2

        # 语音连发 3 条同词表（大小写 / 空白 / 中文逗号差异）：
        # 每条都消费一次 pending，但应用时规范化相同 → 不调用 set_classes，
        # 不重置候选/命中/丢帧计数
        for data in ('CUP, BOTTLE', ' cup ,  bottle ', 'Cup，Bottle'):
            det._on_query(stubs.String(data=data))
            self.assertIsNotNone(
                det._pending_classes,
                '最新词表总是暂存（%r）' % data)
            self.run_infer_once(det)
            self.assertIsNone(det._pending_classes)
        self.assertEqual(backend.set_classes_calls, [['cup', 'bottle']],
                         '重复词表不得再次 set_classes')
        self.assertEqual(det.classes, ['cup', 'bottle'],
                         '命中重复词表时保留原生效词表')
        self.assertIs(det._cand, self.CAND, '重复词表不得清候选')
        self.assertEqual(det._hit, det.stable_frames, '重复词表不得清命中')
        self.assertEqual(det._miss, 2, '重复词表不得清丢帧计数')
        det._publish()
        self.assertTrue(self.last_target(det).valid)

    def test_infer_loop_applied_equivalent_pending_is_noop(self):
        # 即使 pending 被放进（例如与 _on_query 并发/覆盖旧 pending），
        # 应用时与生效词表规范化相同 → 不 set_classes、不重置候选/计数
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        det.classes = ['cup', 'bottle']
        self.seed_detection(det)
        det._miss = 1
        det._pending_classes = ['  CUP ', 'Bottle  ']
        self.run_infer_once(det)
        self.assertEqual(backend.set_classes_calls, [])
        self.assertEqual(det.classes, ['cup', 'bottle'])
        self.assertIs(det._cand, self.CAND)
        self.assertEqual(det._hit, det.stable_frames)
        self.assertEqual(det._miss, 1)
        self.assertIsNone(det._pending_classes)
        logs = [m for lvl, m in det.get_logger().records
                if lvl in ('info', 'debug')]
        self.assertTrue(any('保持检测连续' in m for m in logs), logs)

    def test_different_query_switches_and_resets_candidate_and_counters(self):
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        det.classes = ['cup']
        det._cand = self.CAND
        det._hit = 3
        det._miss = 1
        det._on_query(stubs.String(data='bottle, can'))
        self.assertEqual(det._pending_classes, ['bottle', 'can'])
        self.run_infer_once(det)
        self.assertEqual(backend.set_classes_calls, [['bottle', 'can']])
        self.assertEqual(det.classes, ['bottle', 'can'])
        self.assertIsNone(det._cand)
        self.assertEqual(det._hit, 0)
        self.assertEqual(det._miss, 0)

        # 切回另一词表（哪怕与更早的相同）也必须真正重建
        det._on_query(stubs.String(data='cup'))
        self.run_infer_once(det)
        self.assertEqual(backend.set_classes_calls,
                         [['bottle', 'can'], ['cup']])
        self.assertEqual(det.classes, ['cup'])

    def test_new_pending_overrides_old_pending_with_latest_query(self):
        # pending 尚未应用时又来了与「当前生效」相同的最新词表：
        # 最新消息必须覆盖旧 pending，不能把迟到的旧词表应用上去
        det = self.det
        backend = FakeBackend()
        det._backend = backend
        det.classes = ['cup']
        det._on_query(stubs.String(data='bottle'))     # 待切换
        self.assertEqual(det._pending_classes, ['bottle'])
        det._on_query(stubs.String(data='CUP'))        # 最新：回到生效词表
        self.assertEqual(det._pending_classes, ['CUP'])
        self.run_infer_once(det)
        self.assertEqual(backend.set_classes_calls, [],
                         '最新词表与生效相同 → 跳过，旧 pending 被丢弃')
        self.assertEqual(det.classes, ['cup'])

    def test_lost_frames_keeps_valid_until_threshold_then_clears(self):
        for lost_frames in (1, 3, 8):
            with self.subTest(lost_frames=lost_frames):
                det = self.make_detector(lost_frames=lost_frames)
                det.classes = ['cup']
                self.seed_detection(det)
                # 前 lost_frames-1 帧丢检：候选保留，valid 仍为 True
                for i in range(lost_frames - 1):
                    det._update(None)
                    self.assertIs(det._cand, self.CAND)
                    det._publish()
                    self.assertTrue(self.last_target(det).valid,
                                    '第 %d 帧丢检仍在容限内' % (i + 1))
                # 第 lost_frames 次连续丢检：清候选，valid 才变 false
                det._update(None)
                self.assertIsNone(det._cand)
                self.assertEqual(det._hit, 0)
                det._publish()
                self.assertFalse(self.last_target(det).valid)
                self.assertEqual(self.last_target(det).state,
                                 stubs.Target.STATE_SEARCH)

    def test_miss_counter_resets_when_candidate_seen_again(self):
        det = self.make_detector(lost_frames=5)
        det.classes = ['cup']
        self.seed_detection(det)
        for _ in range(4):
            det._update(None)
        self.assertEqual(det._miss, 4)
        det._publish()
        self.assertTrue(self.last_target(det).valid)
        # 中途重新看到同一候选：miss 清零、hit 继续累加
        det._update(self.CAND)
        self.assertEqual(det._miss, 0)
        self.assertEqual(det._hit, det.stable_frames + 1)
        # 再来 4 次丢检仍不应清候选（证明不是累计计数）
        for _ in range(4):
            det._update(None)
        self.assertIs(det._cand, self.CAND)
        det._publish()
        self.assertTrue(self.last_target(det).valid)

    def test_lost_hold_sec_requires_both_time_and_frames(self):
        det = self.make_detector(lost_frames=5, lost_hold_sec=1.0)
        det.classes = ['cup']
        self.seed_detection(det)
        # 最近一次命中就在当前时刻（生产由 _update(cand) 写入 _dets_t）
        det._dets_t = self.clock.monotonic()
        # 连续 5 帧丢检但仅经过 0.1s：帧数已到、时间未到 → 候选保持 valid
        for i in range(5):
            self.clock.advance(0.02)
            det._update(None)
        self.assertEqual(det._miss, 5)
        self.assertIs(det._cand, self.CAND, '不足 lost_hold_sec 不清候选')
        det._publish()
        self.assertTrue(self.last_target(det).valid)
        # 继续丢检但未到 1s：仍保持
        self.clock.advance(0.5)
        det._update(None)
        self.assertIs(det._cand, self.CAND)
        # 距最近命中满 1s 后：下一次丢检才清候选 → valid 变 false
        self.clock.advance(0.5)
        det._update(None)
        self.assertIsNone(det._cand)
        self.assertEqual(det._hit, 0)
        det._publish()
        self.assertFalse(self.last_target(det).valid)

        # 再次命中会刷新 _dets_t 并清零 miss：时间下限重新起算
        det._update(self.CAND)
        self.assertEqual(det._miss, 0)
        self.assertEqual(det._dets_t, self.clock.t)
        for _ in range(5):
            det._update(None)
        self.assertIs(det._cand, self.CAND,
                      '刷新 _dets_t 后 5 帧丢检不足 1s，不应清候选')

    def test_lost_hold_sec_default_zero_uses_only_lost_frames(self):
        det = self.make_detector(lost_frames=3)
        self.assertEqual(det.lost_hold_sec, 0.0)
        det.classes = ['cup']
        self.seed_detection(det)
        for _ in range(2):
            det._update(None)
        self.assertIs(det._cand, self.CAND)
        # 时间几乎不前进，但帧数到 3 就清（与旧行为一致）
        det._update(None)
        self.assertIsNone(det._cand)
        self.assertEqual(det._hit, 0)

    def test_conf_hyst_only_extends_locked_candidate(self):
        cand = (10.0, 10.0, 60.0, 220.0, 'cup', 0.25)
        near_low = (11.0, 10.0, 61.0, 220.0, 'cup', 0.21)
        # 默认 conf_hyst=0：已锁定候选也要求 >= conf_min，行为与旧版一致
        det0 = self.make_detector(conf_min=0.25)
        det0.classes = ['cup']
        self.assertEqual(det0.conf_hyst, 0.0)
        self.assertIsNone(det0._pick([near_low], 640, 480, cand))

        det = self.make_detector(conf_min=0.25, conf_hyst=0.05)
        det.classes = ['cup']
        # 已锁定候选：同类、IoU>=iou_min、分数 >= 0.25-0.05=0.20 → 续检
        picked = det._pick([near_low], 640, 480, cand)
        self.assertIsNotNone(picked)
        self.assertAlmostEqual(picked[5], 0.21, places=6)
        # 新候选（无 hold）门槛仍是 conf_min=0.25（不降低）
        self.assertIsNone(det._pick([near_low], 640, 480, None))
        self.assertIsNone(det._pick(
            [(11.0, 10.0, 61.0, 220.0, 'cup', 0.24)], 640, 480, None))
        self.assertIsNotNone(det._pick(
            [(11.0, 10.0, 61.0, 220.0, 'cup', 0.25)], 640, 480, None))
        # 位置不匹配（IoU < iou_min）或不同类别：不续检
        far = (300.0, 10.0, 350.0, 220.0, 'cup', 0.21)
        self.assertIsNone(det._pick([far], 640, 480, cand))
        other_label = (11.0, 10.0, 61.0, 220.0, 'bottle', 0.21)
        self.assertIsNone(det._pick([other_label], 640, 480, cand))
        # 几何过滤不放宽：超 h_max 的低分框即使有 hold 也拒绝
        tall = (10.0, 0.0, 60.0, 470.0, 'cup', 0.21)
        self.assertIsNone(det._pick([tall], 640, 480, cand))
        # 低于续检下限(0.20)仍拒绝
        too_low = (11.0, 10.0, 61.0, 220.0, 'cup', 0.19)
        self.assertIsNone(det._pick([too_low], 640, 480, cand))

    def test_conf_hyst_end_to_end_keeps_valid_across_threshold_jitter(self):
        det = self.make_detector(conf_min=0.25, conf_hyst=0.05, lost_frames=15)
        backend = FakeBackend()
        det._backend = backend
        det._w, det._h = 640, 480
        det.classes = ['cup']
        # 已稳定候选
        det._cand = (10.0, 10.0, 60.0, 220.0, 'cup', 0.26)
        det._hit = det.stable_frames
        # 5 帧低分抖动（0.21–0.24，低于 conf_min 但在迟滞下限之上）
        for score in (0.24, 0.21, 0.23, 0.22, 0.24):
            box = (11.0, 10.0, 61.0, 220.0, 'cup', score)
            with det._lock:
                hold = det._cand
            det._update(det._pick([box], 640, 480, hold))
            det._publish()
            self.assertTrue(self.last_target(det).valid,
                            'score=%.2f 的边界抖动不应打断识别框' % score)
        self.assertEqual(det._miss, 0)
        self.assertEqual(backend.set_classes_calls, [])


if __name__ == '__main__':
    unittest.main()
