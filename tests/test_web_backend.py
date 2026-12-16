# -*- coding: utf-8 -*-
"""web/server.py 离线回归测试（stub rclpy/消息，Flask test_client，无真实 ROS）。

覆盖：
- /api/status 新增 pose_source / progress；
- STATE['pose'] 优先来自 /amcl_pose（map 系），/utlidar/robot_pose 仅在
  从未收到 AMCL 时回退；收到过 AMCL 后即使过很久也不再被 lidar 覆盖；
- /search/progress JSON 容错解析（失败保存 {}）；
- /api/search/status 附带 progress。
"""
import copy
import io
import json
import os
import shutil
import signal
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import ros_stubs as stubs  # noqa: E402


class WebBackendTestBase(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stubs.install()
        cls.server = stubs.load_script_module(
            'go2_test_web_backend_server', 'scripts/web/server.py')

    def setUp(self):
        server = self.server
        self._saved_state = copy.deepcopy(server.STATE)
        self._saved_job = copy.deepcopy(server.SEARCH_JOB)
        self._saved_amcl_at = server._AMCL_POSE_AT
        self._saved_node = server.NODE
        self._saved_waypoints_file = server.WAYPOINTS_FILE
        self._saved_voice = server.VOICE_SH
        self._saved_wav = server.WAV_FILE
        self._saved_voice_proc = server._VOICE_PROC
        self._saved_aborted_jobs = set(server._ABORTED_VOICE_JOBS)
        self._saved_options_rev = server._OPTIONS_REV
        self._saved_options_pending = (dict(server._OPTIONS_PENDING)
                                       if server._OPTIONS_PENDING else None)
        self._saved_voice_upload_dir = server.VOICE_UPLOAD_DIR
        self._saved_voice_max_bytes = server.VOICE_MAX_BYTES
        self._saved_voice_body_slack = server.VOICE_BODY_SLACK
        self._saved_voice_max_files = server.VOICE_MAX_FILES
        self._saved_max_content_length = server.app.config.get('MAX_CONTENT_LENGTH')
        # 服务状态聚合（测试默认关闭 1314 HTTP 探测；不访问真实网络）
        self._saved_stream_probe_enabled = server.STREAM_PROBE_ENABLED
        self._saved_stream_probe_ttl = server.STREAM_PROBE_TTL_S
        self._saved_stream_probe_url = server.STREAM_STATUS_URL
        self._saved_actuator_stale = server.ACTUATOR_STATUS_STALE_S
        self._saved_heartbeat_stale = server.SERVICE_HEARTBEAT_STALE_S
        self._saved_nav2_cache = (
            server._NAV2_CACHE.get('at'), server._NAV2_CACHE.get('result'))
        self.tmpdir = tempfile.mkdtemp(prefix='go2_web_backend_test_')
        self.addCleanup(shutil.rmtree, self.tmpdir, True)

        server.WAYPOINTS_FILE = os.path.join(self.tmpdir, 'waypoints.txt')
        # 测试中绝不执行真实 ~/go2/voice.sh，也绝不写真实 ~/go2/voice_uploads
        server.VOICE_SH = os.path.join(self.tmpdir, 'voice.sh')
        server.WAV_FILE = os.path.join(self.tmpdir, 'box.wav')
        server.VOICE_UPLOAD_DIR = os.path.join(self.tmpdir, 'voice_uploads')
        server.NODE = None
        server._AMCL_POSE_AT = None
        server._VOICE_PROC = None
        server._ABORTED_VOICE_JOBS.clear()
        # 搜索方式确认状态跨用例隔离（避免上一个用例的未确认请求影响本用例）
        server._OPTIONS_REV = 0
        server._OPTIONS_PENDING = None
        # 服务状态聚合：默认不探测真实 1314；清空缓存；阈值固定便于断言
        server.STREAM_PROBE_ENABLED = False
        server.STREAM_PROBE_TTL_S = 2.0
        server.STREAM_STATUS_URL = 'http://192.168.123.18:1314/status'
        server.ACTUATOR_STATUS_STALE_S = 3.0
        server.SERVICE_HEARTBEAT_STALE_S = 3.0
        server._reset_service_caches()
        server.STATE.clear()
        server.STATE.update({
            'mode': 'stop',
            'state': 'IDLE',
            'target': {'valid': False, 'label': '', 'score': 0.0,
                       'distance_m': 0.0, 'dx_px': 0.0},
            'cmd_vel': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
            'pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'pose_source': 'none',
            'progress': {},
            'plan': [],
            'waypoints': [],
            'query': '',
            'estop': False,
        })
        server.app.testing = True
        self.client = server.app.test_client()
        # WebNode 只是 FakeNodeBase：只登记发布器/订阅，不创建 participant
        self.node = server.WebNode()

    def tearDown(self):
        server = self.server
        # 保险：任何测试遗留的本地 voice 进程组都必须清掉
        try:
            server._terminate_active_voice()
        except Exception:                        # noqa: BLE001
            pass
        server._VOICE_PROC = self._saved_voice_proc
        server._ABORTED_VOICE_JOBS.clear()
        server._ABORTED_VOICE_JOBS.update(self._saved_aborted_jobs)
        server._OPTIONS_REV = self._saved_options_rev
        server._OPTIONS_PENDING = (dict(self._saved_options_pending)
                                  if self._saved_options_pending else None)
        server.STATE.clear()
        server.STATE.update(self._saved_state)
        server.SEARCH_JOB.clear()
        server.SEARCH_JOB.update(self._saved_job)
        server._AMCL_POSE_AT = self._saved_amcl_at
        server.NODE = self._saved_node
        server.WAYPOINTS_FILE = self._saved_waypoints_file
        server.VOICE_SH = self._saved_voice
        server.WAV_FILE = self._saved_wav
        server.VOICE_UPLOAD_DIR = self._saved_voice_upload_dir
        server.VOICE_MAX_BYTES = self._saved_voice_max_bytes
        server.VOICE_BODY_SLACK = self._saved_voice_body_slack
        server.VOICE_MAX_FILES = self._saved_voice_max_files
        server.app.config['MAX_CONTENT_LENGTH'] = self._saved_max_content_length
        server.STREAM_PROBE_ENABLED = self._saved_stream_probe_enabled
        server.STREAM_PROBE_TTL_S = self._saved_stream_probe_ttl
        server.STREAM_STATUS_URL = self._saved_stream_probe_url
        server.ACTUATOR_STATUS_STALE_S = self._saved_actuator_stale
        server.SERVICE_HEARTBEAT_STALE_S = self._saved_heartbeat_stale
        with server._NAV2_CACHE_LOCK:
            server._NAV2_CACHE['at'] = self._saved_nav2_cache[0]
            server._NAV2_CACHE['result'] = self._saved_nav2_cache[1]
        with server.LOCK:
            server.STATE.pop('_stream_probe', None)

    # ------------------------------------------------------------ helpers
    def status(self):
        resp = self.client.get('/api/status')
        self.assertEqual(resp.status_code, 200)
        return resp.get_json()

    def deliver_amcl(self, x, y, yaw=0.0):
        self.node.deliver('/amcl_pose', stubs.make_amcl_pose(x, y, yaw))

    def deliver_lidar(self, x, y, yaw=0.0):
        self.node.deliver('/utlidar/robot_pose', stubs.make_pose(x, y, yaw=yaw))

    def deliver_progress(self, data):
        self.node.deliver('/search/progress', stubs.String(data=data))

    def deliver_estop(self, value):
        self.node.deliver('/search/estop', stubs.Bool(bool(value)))

    def wait_until(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.02)
        return bool(predicate())

    @staticmethod
    def group_alive(pgid):
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    def write_voice_script(self, body):
        """在临时目录写一个只操作本地 sleep/echo 的 voice.sh 替身。"""
        path = os.path.join(self.tmpdir, 'voice_%d.sh' % int(time.time() * 1e6))
        with open(path, 'w', encoding='utf-8', newline='\n') as f:
            f.write('#!/usr/bin/env bash\n' + body + '\n')
        with open(self.server.WAV_FILE, 'w', encoding='utf-8') as f:
            f.write('RIFF')
        self.server.VOICE_SH = path
        return path


class WebPoseTests(WebBackendTestBase):
    def test_subscriptions_and_initial_status(self):
        for topic in ('/amcl_pose', '/utlidar/robot_pose', '/search/progress'):
            self.assertIn(topic, self.node._subscriptions)
        st = self.status()
        self.assertEqual(st['pose_source'], 'none')
        self.assertEqual(st['progress'], {})
        self.assertEqual(st['pose'], {'x': 0.0, 'y': 0.0, 'yaw': 0.0})

    def test_amcl_pose_updates_pose_and_source(self):
        self.deliver_amcl(5.0, 1.0, yaw=1.5707963267948966)
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)
        self.assertAlmostEqual(st['pose']['y'], 1.0)
        self.assertAlmostEqual(st['pose']['yaw'], 1.5707963267948966, places=6)

    def test_lidar_used_as_fallback_without_amcl(self):
        self.deliver_lidar(2.0, -3.0, yaw=-1.5707963267948966)
        st = self.status()
        self.assertEqual(st['pose_source'], 'lidar')
        self.assertAlmostEqual(st['pose']['x'], 2.0)
        self.assertAlmostEqual(st['pose']['y'], -3.0)
        self.assertAlmostEqual(st['pose']['yaw'], -1.5707963267948966, places=6)

    def test_fresh_amcl_is_not_overwritten_by_lidar(self):
        self.deliver_lidar(2.0, -3.0)     # 先回退
        st = self.status()
        self.assertEqual(st['pose_source'], 'lidar')

        self.deliver_amcl(5.0, 1.0)       # AMCL 到达 -> map 系
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)

        self.deliver_lidar(2.0, -3.0)     # AMCL 新鲜：lidar 不应覆盖
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)
        self.assertAlmostEqual(st['pose']['y'], 1.0)

    def test_lidar_never_overwrites_after_amcl_even_after_60s(self):
        self.deliver_amcl(5.0, 1.0)
        future = time.monotonic() + 60.0
        # 模拟 AMCL 之后长时间不再发布（60s 后）：lidar 仍不得覆盖 map 系位姿
        with mock.patch.object(self.server.time, 'monotonic',
                               return_value=future):
            self.deliver_lidar(2.0, -3.0)
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)
        self.assertAlmostEqual(st['pose']['y'], 1.0)

        # 再推进到 1 小时后依然保持 AMCL（不因过期回退）
        with mock.patch.object(self.server.time, 'monotonic',
                               return_value=future + 3600.0):
            self.deliver_lidar(2.0, -3.0)
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)
        self.assertAlmostEqual(st['pose']['y'], 1.0)

    def test_on_pose_alias_falls_back_only_before_amcl(self):
        self.node._on_pose(stubs.make_pose(2.0, -3.0))
        st = self.status()
        self.assertEqual(st['pose_source'], 'lidar')
        self.assertAlmostEqual(st['pose']['x'], 2.0)

        self.deliver_amcl(5.0, 1.0)
        self.node._on_pose(stubs.make_pose(2.0, -3.0))
        st = self.status()
        self.assertEqual(st['pose_source'], 'amcl')
        self.assertAlmostEqual(st['pose']['x'], 5.0)
        self.assertAlmostEqual(st['pose']['y'], 1.0)


class WebProgressTests(WebBackendTestBase):
    SAMPLE = {
        'state': 'SCAN',
        'task_id': 3,
        'started_at': 1797331260.5,
        'elapsed_sec': 12.5,
        'waypoints_total': 7,
        'scan_points_total': 25,
        'nav_idx': 2,
        'target_valid': True,
        'target_label': 'box',
        'timeout_sec': 1800.0,
    }

    def test_progress_valid_json_is_cached_and_returned(self):
        self.deliver_progress(json.dumps(self.SAMPLE))
        st = self.status()
        self.assertEqual(st['progress'], self.SAMPLE)
        resp = self.client.get('/api/search/status')
        self.assertEqual(resp.status_code, 200)
        body = resp.get_json()
        self.assertTrue(body['ok'])
        self.assertEqual(body['progress'], self.SAMPLE)
        self.assertIn('search_job', body)

    def test_progress_invalid_json_saves_empty_dict(self):
        self.deliver_progress(json.dumps(self.SAMPLE))
        self.assertEqual(self.status()['progress'], self.SAMPLE)
        for bad in ('not json', '{broken', '', 'null', '[1, 2, 3]', '"str"',
                    '42'):
            self.deliver_progress(bad)
            self.assertEqual(self.status()['progress'], {},
                             '无效 progress 应保存 {}：%r' % bad)

    def test_status_survives_missing_progress_key(self):
        with self.server.LOCK:
            self.server.STATE.pop('progress', None)
        st = self.status()
        self.assertIn('progress', st)
        self.assertEqual(st['progress'], {})


class WebEstopTests(WebBackendTestBase):
    """C-07：/search/estop、/api/stop 锁存+杀 voice、/api/reset、409、SIGTERM。"""

    def test_node_kwargs_topics_and_initial_estop_status(self):
        self.assertEqual(
            self.node.init_kwargs.get('start_parameter_services'), False)
        self.assertFalse(self.node.start_parameter_services)
        self.assertIn('/search/estop', self.node._subscriptions)
        self.assertIn('/search/reset', self.node._publishers)
        self.assertIs(self.status().get('estop'), False)

    def test_estop_topic_updates_status(self):
        self.deliver_estop(True)
        self.assertTrue(self.status()['estop'])
        self.deliver_estop(False)
        self.assertFalse(self.status()['estop'])

    def test_search_returns_409_when_estop_latched_without_starting_voice(self):
        with self.server.LOCK:
            self.server.STATE['estop'] = True
        self.write_voice_script(
            'echo "识别结果: 杯"\necho "目标词表: cup"\nexit 0')
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(resp.get_json(), {
            'ok': False,
            'error': '急停锁存中，需先复位',
            'estop': True,
        })
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'idle')
        self.assertFalse(job['running'])
        self.assertIsNone(self.server._VOICE_PROC)

    def test_stop_publishes_abort_triple_and_mode_stop(self):
        self.server.NODE = self.node
        resp = self.client.post('/api/stop')
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json(), {'ok': True})
        self.assertEqual(len(self.node.abort_pub.messages), 3)
        self.assertEqual(len(self.node.mode_pub.messages), 1)
        self.assertEqual(self.node.mode_pub.messages[-1].data, 'stop')
        # 无运行中任务时保持最近任务历史，不凭空写 error
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')

    def test_stop_kills_voice_process_group_and_keeps_job_error(self):
        self.write_voice_script(
            'echo "识别结果: 测试"\n'
            'echo "目标词表: cup"\n'
            'sleep 30 &\n'
            'wait\n')
        self.server.NODE = self.node
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        proc = self.server._VOICE_PROC
        pgid = proc.pid
        self.assertTrue(self.group_alive(pgid), 'voice 进程组应已启动')
        self.assertTrue(self.server._search_job_snapshot()['running'])

        resp = self.client.post('/api/stop')
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: not self.group_alive(pgid), 3.0),
            'voice 整个进程组（含子 sleep）必须被终止')
        self.assertTrue(self.wait_until(lambda: proc.poll() is not None, 3.0))
        time.sleep(0.15)   # 给被杀线程走完结束回调，验证不会覆盖状态
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'error')
        self.assertFalse(job['running'])
        self.assertIsNotNone(job['finished_at'])
        self.assertIn('急停中止', job['message'])
        self.assertEqual(len(self.node.abort_pub.messages), 3)
        self.assertEqual(self.node.mode_pub.messages[-1].data, 'stop')

    def test_reset_publishes_reset_triple_and_does_not_start_search(self):
        self.server.NODE = self.node
        with self.server.LOCK:
            self.server.STATE['estop'] = True
        resp = self.client.post('/api/reset')
        self.assertEqual(resp.status_code, 200)
        body = resp.get_json()
        self.assertTrue(body['ok'])
        self.assertIn('/search/reset', body.get('message', ''))
        self.assertEqual(len(self.node.reset_pub.messages), 3)
        self.assertEqual(len(self.node.abort_pub.messages), 0)
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')
        self.assertIsNone(self.server._VOICE_PROC)

    def test_sigterm_terminates_voice_process_group_then_exits(self):
        self.write_voice_script('sleep 30 &\nwait\n')
        self.server.NODE = self.node
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        proc = self.server._VOICE_PROC
        pgid = proc.pid
        with mock.patch.object(self.server.os, '_exit') as fake_exit:
            self.server._on_sigterm(signal.SIGTERM, None)
        fake_exit.assert_called_once_with(0)
        self.assertTrue(self.wait_until(
            lambda: not self.group_alive(pgid), 3.0))
        self.assertTrue(self.wait_until(
            lambda: not self.server._search_job_snapshot()['running'], 3.0))

    def test_normal_voice_job_still_finishes_ok(self):
        self.write_voice_script(
            'echo "识别结果: 找杯子"\n'
            'echo "目标词表: cup"\n'
            'exit 0\n')
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._search_job_snapshot()['state']
            in ('ok', 'error'), 3.0))
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'ok')
        self.assertEqual(job['exit_code'], 0)
        self.assertEqual(job['recognized_text'], '找杯子')
        self.assertEqual(job['query'], 'cup')


class WebVoiceUploadTests(WebBackendTestBase):
    """POST /api/voice：浏览器上传音频 → voice.sh（离线、临时目录、假脚本）。

    不调用真实 whisper / 真实录音；所有音频都是假字节，voice.sh 用临时 bash 替身。
    """

    SCRIPT_OK = (
        'echo "ARG:$1"\n'
        'echo "识别结果: 找红色的杯子"\n'
        'echo "目标词表: red cup, cup"\n'
        'exit 0\n'
    )
    MIME_BY_EXT = {
        'wav': 'audio/wav',
        'webm': 'audio/webm',
        'ogg': 'audio/ogg',
        'mp3': 'audio/mpeg',
        'm4a': 'audio/mp4',
    }

    # ------------------------------------------------------------ helpers
    def uploads(self):
        d = self.server.VOICE_UPLOAD_DIR
        if not os.path.isdir(d):
            return []
        return sorted(os.listdir(d))

    def post_audio(self, data=b'RIFFxxxx', filename='sample.wav', mime=None):
        if mime is None:
            ext = filename.rsplit('.', 1)[-1].lower() if '.' in filename else ''
            mime = self.MIME_BY_EXT.get(ext, 'application/octet-stream')
        return self.client.post(
            '/api/voice',
            data={'file': (io.BytesIO(data), filename, mime)},
            content_type='multipart/form-data',
        )

    def wait_done(self, timeout=5.0):
        return self.wait_until(
            lambda: not self.server._search_job_snapshot()['running'], timeout)

    # ------------------------------------------------------------ tests
    def test_upload_starts_job_with_server_generated_name_and_source(self):
        self.write_voice_script(self.SCRIPT_OK)
        payload = b'RIFF' + b'\x00' * 120
        resp = self.post_audio(payload, filename='..\\..\\my voice.wav',
                               mime='audio/wav')
        self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
        body = resp.get_json()
        self.assertTrue(body['ok'])
        self.assertTrue(body['running'])
        self.assertIn('voice.sh', body['message'])
        self.assertEqual(body['search_job']['state'], 'running')
        self.assertEqual(body['search_job']['source'], 'web_voice')

        files = self.uploads()
        self.assertEqual(len(files), 1)
        name = files[0]
        self.assertRegex(name, r'^voice_\d+\.wav$')
        self.assertNotIn('my voice', name)
        saved = os.path.join(self.server.VOICE_UPLOAD_DIR, name)
        with open(saved, 'rb') as f:
            self.assertEqual(f.read(), payload)

        self.assertTrue(self.wait_done(5.0))
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'ok', job)
        self.assertEqual(job['exit_code'], 0)
        self.assertEqual(job['source'], 'web_voice')
        self.assertEqual(job['recognized_text'], '找红色的杯子')
        self.assertEqual(job['query'], 'red cup, cup')
        # 证明传给 voice.sh 的正是服务端保存的上传文件路径
        self.assertIn('ARG:' + saved, job['stdout_tail'])
        # /api/status 与 /api/search/status 均可见 source
        self.assertEqual(self.status()['search_job']['source'], 'web_voice')
        st = self.client.get('/api/search/status').get_json()
        self.assertEqual(st['search_job']['source'], 'web_voice')
        self.assertIsNotNone(st['search_job']['finished_at'])

    def test_accepts_webm_ogg_mp3_m4a_and_raw_audio_body(self):
        self.write_voice_script(self.SCRIPT_OK)
        for filename, ext in (('clip.webm', 'webm'), ('clip.ogg', 'ogg'),
                              ('clip.mp3', 'mp3'), ('clip.m4a', 'm4a')):
            resp = self.post_audio(b'fake-' + ext.encode(), filename=filename,
                                   mime=self.MIME_BY_EXT[ext])
            self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
            self.assertEqual(resp.get_json()['search_job']['source'], 'web_voice')
            self.assertTrue(self.wait_done(5.0))
            self.assertEqual(self.server._search_job_snapshot()['state'], 'ok')
        files = self.uploads()
        for ext in ('webm', 'ogg', 'mp3', 'm4a'):
            self.assertTrue(any(n.endswith('.' + ext) for n in files),
                            '应保存 .%s：%r' % (ext, files))

        # multipart 之外：audio/* 原始请求体（扩展名由 Content-Type 推断）
        raw = b'raw-webm-bytes'
        resp = self.client.post('/api/voice', data=raw,
                                content_type='audio/webm;codecs=opus')
        self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
        self.assertTrue(self.wait_done(5.0))
        new_files = self.uploads()
        self.assertTrue(any(n.endswith('.webm') for n in new_files))
        raw_saved = False
        for n in new_files:
            with open(os.path.join(self.server.VOICE_UPLOAD_DIR, n), 'rb') as f:
                if f.read() == raw:
                    raw_saved = True
                    break
        self.assertTrue(raw_saved, 'audio/* 原始 body 应原样保存为 .webm')

    def test_empty_or_bad_body_returns_400_without_starting_job(self):
        self.write_voice_script(self.SCRIPT_OK)
        # 完全没有请求体
        resp = self.client.post('/api/voice')
        self.assertEqual(resp.status_code, 400)
        self.assertFalse(resp.get_json()['ok'])
        # multipart 但缺少 file 字段
        resp = self.client.post('/api/voice', data={'other': 'x'},
                                content_type='multipart/form-data')
        self.assertEqual(resp.status_code, 400)
        self.assertIn('file', resp.get_json()['error'])
        # 空文件
        resp = self.post_audio(b'', filename='empty.wav', mime='audio/wav')
        self.assertEqual(resp.status_code, 400)
        self.assertIn('空', resp.get_json()['error'])
        # 非 multipart 且非 audio/*
        resp = self.client.post('/api/voice', data=b'hello',
                                content_type='text/plain')
        self.assertEqual(resp.status_code, 400)
        # 不支持的扩展名
        resp = self.post_audio(b'abc', filename='evil.exe', mime='audio/wav')
        self.assertEqual(resp.status_code, 400)
        self.assertIn('不支持', resp.get_json()['error'])
        # 不支持的 Content-Type
        resp = self.post_audio(b'abc', filename='a.wav', mime='text/plain')
        self.assertEqual(resp.status_code, 400)
        # 扩展名与 Content-Type 不一致
        resp = self.post_audio(b'abc', filename='a.wav', mime='audio/webm')
        self.assertEqual(resp.status_code, 400)
        self.assertIn('不一致', resp.get_json()['error'])
        # 没有扩展名且 Content-Type 无法推断
        resp = self.post_audio(b'abc', filename='noext',
                               mime='application/octet-stream')
        self.assertEqual(resp.status_code, 400)
        # 以上都不应落盘，也不应启动任务
        self.assertEqual(self.uploads(), [])
        jobs = self.server._search_job_snapshot()
        self.assertEqual(jobs['state'], 'idle')
        self.assertFalse(jobs['running'])

    def test_oversize_upload_returns_413(self):
        self.write_voice_script(self.SCRIPT_OK)
        with mock.patch.object(self.server, 'VOICE_MAX_BYTES', 1024), \
             mock.patch.object(self.server, 'VOICE_BODY_SLACK', 512):
            # 请求体整体超限（Content-Length 粗筛）
            resp = self.post_audio(b'x' * 2048, filename='big.wav',
                                   mime='audio/wav')
            self.assertEqual(resp.status_code, 413)
            body = resp.get_json()
            self.assertFalse(body['ok'])
            self.assertIn('过大', body['error'])
            # 请求体未超整体上限，但音频文件本身超过 VOICE_MAX_BYTES
            resp2 = self.post_audio(b'x' * 1025, filename='big2.wav',
                                    mime='audio/wav')
            self.assertEqual(resp2.status_code, 413)
            self.assertFalse(resp2.get_json()['ok'])
        self.assertEqual(self.uploads(), [])
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')

    def test_default_limits(self):
        self.assertEqual(self.server.VOICE_MAX_FILES, 20)
        with mock.patch.object(self.server, 'VOICE_MAX_BYTES', 10 * 1024 * 1024):
            self.assertEqual(self.server._voice_limit_text(), '10 MB')
        if 'GO2_VOICE_MAX_BYTES' not in os.environ:
            self.assertEqual(self.server.VOICE_MAX_BYTES, 10 * 1024 * 1024)

    def test_estop_returns_409_and_saves_nothing(self):
        self.write_voice_script(self.SCRIPT_OK)
        with self.server.LOCK:
            self.server.STATE['estop'] = True
        resp = self.post_audio()
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(resp.get_json(), {
            'ok': False,
            'error': '急停锁存中，需先复位',
            'estop': True,
        })
        self.assertEqual(self.uploads(), [])
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'idle')
        self.assertFalse(job['running'])
        self.assertIsNone(self.server._VOICE_PROC)

    def test_busy_returns_409_for_voice_and_search(self):
        self.write_voice_script('sleep 30 &\nwait\n')
        resp = self.post_audio(b'RIFF-a', filename='a.wav', mime='audio/wav')
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        first_files = self.uploads()
        self.assertEqual(len(first_files), 1)
        first_job = self.server._search_job_snapshot()

        # 同一时刻第二个 /api/voice：busy 409，不落盘、不覆盖当前任务
        resp2 = self.post_audio(b'RIFF-b', filename='b.wav', mime='audio/wav')
        self.assertEqual(resp2.status_code, 409)
        body = resp2.get_json()
        self.assertFalse(body['ok'])
        self.assertTrue(body['busy'])
        self.assertTrue(body['running'])
        self.assertIn('已有搜索任务在执行', body['message'])
        self.assertEqual(body['search_job']['id'], first_job['id'])
        self.assertEqual(body['search_job']['source'], 'web_voice')
        self.assertEqual(self.uploads(), first_files)
        # 与 /api/search 的 409 语义一致
        resp3 = self.client.post('/api/search')
        self.assertEqual(resp3.status_code, 409)
        self.assertTrue(resp3.get_json()['busy'])
        self.assertEqual(self.server._search_job_snapshot()['id'],
                         first_job['id'])

        # 清理：/api/stop 杀 voice 任务
        self.client.post('/api/stop')
        self.assertTrue(self.wait_done(5.0))

    def test_voice_returns_409_when_box_search_job_running(self):
        self.write_voice_script('sleep 30 &\nwait\n')
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json()['search_job']['source'], 'box.wav')
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        resp2 = self.post_audio()
        self.assertEqual(resp2.status_code, 409)
        body = resp2.get_json()
        self.assertTrue(body['busy'])
        self.assertEqual(body['search_job']['source'], 'box.wav')
        self.assertEqual(self.uploads(), [])
        self.client.post('/api/stop')
        self.assertTrue(self.wait_done(5.0))

    def test_stop_aborts_voice_upload_job_and_keeps_error(self):
        self.write_voice_script(
            'echo "识别结果: 测试"\n'
            'echo "目标词表: cup"\n'
            'sleep 30 &\n'
            'wait\n')
        self.server.NODE = self.node
        resp = self.post_audio()
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        proc = self.server._VOICE_PROC
        pgid = proc.pid
        self.assertTrue(self.group_alive(pgid), 'voice 进程组应已启动')
        self.assertTrue(self.server._search_job_snapshot()['running'])

        resp = self.client.post('/api/stop')
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json(), {'ok': True})
        self.assertTrue(self.wait_until(
            lambda: not self.group_alive(pgid), 3.0),
            'voice 整个进程组（含子 sleep）必须被终止')
        self.assertTrue(self.wait_until(lambda: proc.poll() is not None, 3.0))
        time.sleep(0.15)   # 给被杀线程走完结束回调，验证不会覆盖状态
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'error')
        self.assertFalse(job['running'])
        self.assertIsNotNone(job['finished_at'])
        self.assertIn('急停中止', job['message'])
        self.assertEqual(job['source'], 'web_voice')
        self.assertEqual(len(self.node.abort_pub.messages), 3)
        self.assertEqual(self.node.mode_pub.messages[-1].data, 'stop')

    def test_sigterm_terminates_voice_upload_process_group(self):
        self.write_voice_script('sleep 30 &\nwait\n')
        resp = self.post_audio()
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_until(
            lambda: self.server._VOICE_PROC is not None))
        proc = self.server._VOICE_PROC
        pgid = proc.pid
        with mock.patch.object(self.server.os, '_exit') as fake_exit:
            self.server._on_sigterm(signal.SIGTERM, None)
        fake_exit.assert_called_once_with(0)
        self.assertTrue(self.wait_until(
            lambda: not self.group_alive(pgid), 3.0))
        self.assertTrue(self.wait_until(
            lambda: not self.server._search_job_snapshot()['running'], 3.0))

    def test_voice_job_timeout_kills_process_group(self):
        self.write_voice_script('sleep 30 &\nwait\n')
        with mock.patch.object(self.server, 'SEARCH_TIMEOUT_S', 0.6):
            resp = self.post_audio()
            self.assertEqual(resp.status_code, 200)
            self.assertTrue(self.wait_until(
                lambda: self.server._VOICE_PROC is not None, 2.0))
            proc = self.server._VOICE_PROC
            pgid = proc.pid
            self.assertTrue(self.wait_until(
                lambda: self.server._search_job_snapshot()['state']
                == 'error', 6.0))
            job = self.server._search_job_snapshot()
            self.assertIn('超时', job['message'])
            self.assertFalse(job['running'])
            self.assertEqual(job['source'], 'web_voice')
            self.assertTrue(self.wait_until(
                lambda: not self.group_alive(pgid), 3.0))

    def test_voice_job_failure_records_error_with_stderr(self):
        self.write_voice_script(
            'echo "没从这句话里解析出目标物体"\n'
            'echo "some stderr line" >&2\n'
            'exit 1\n')
        resp = self.post_audio()
        self.assertEqual(resp.status_code, 200)
        self.assertTrue(self.wait_done(5.0))
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'error')
        self.assertEqual(job['exit_code'], 1)
        self.assertTrue(job['message'].startswith('voice.sh 失败（退出码 1）'))
        self.assertIn('没从这句话里解析出目标物体', job['message'])
        self.assertIn('some stderr line', job['stderr_tail'])
        self.assertEqual(job['source'], 'web_voice')

    def test_upload_prune_keeps_at_most_20_newest(self):
        self.write_voice_script(self.SCRIPT_OK)
        upload_dir = self.server.VOICE_UPLOAD_DIR
        os.makedirs(upload_dir, exist_ok=True)
        base = time.time() - 1000.0
        old_names = []
        for i in range(25):
            name = 'old_%02d.wav' % i
            p = os.path.join(upload_dir, name)
            with open(p, 'wb') as f:
                f.write(b'x')
            os.utime(p, (base + i, base + i))
            old_names.append(name)
        with mock.patch.object(self.server, 'VOICE_MAX_FILES', 20):
            resp = self.post_audio(b'RIFFnew', filename='new.wav',
                                   mime='audio/wav')
            self.assertEqual(resp.status_code, 200)
            files = self.uploads()
            self.assertEqual(len(files), 20, files)
            self.assertTrue(any(n.startswith('voice_') and n.endswith('.wav')
                                for n in files), files)
            for n in old_names[:6]:
                self.assertNotIn(n, files)
            for n in old_names[6:]:
                self.assertIn(n, files)
        self.assertTrue(self.wait_done(5.0))
        self.assertEqual(self.server._search_job_snapshot()['state'], 'ok')

    def test_search_job_source_is_box_wav_for_existing_endpoint(self):
        self.write_voice_script(self.SCRIPT_OK)
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json()['search_job']['source'], 'box.wav')
        self.assertTrue(self.wait_done(5.0))
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'ok')
        self.assertEqual(job['source'], 'box.wav')
        self.assertEqual(job['recognized_text'], '找红色的杯子')
        self.assertEqual(job['query'], 'red cup, cup')


class WebSearchOptionsTests(WebBackendTestBase):
    """POST /api/options（rev 确认）与 /api/status.search_options（只看 progress）。"""

    def setUp(self):
        super().setUp()
        self.server.NODE = self.node

    def post_options(self, payload):
        return self.client.post('/api/options', json=payload)

    def published_options(self):
        return [json.loads(m.data) for m in self.node.options_pub.messages]

    def deliver_echo(self, msg):
        self.deliver_progress(json.dumps({
            'state': 'IDLE',
            'task_id': 0,
            'search_mode': msg.get('mode'),
            'scan_in_place': msg.get('scan_in_place'),
            'options_rev': msg.get('rev'),
            'result': '',
        }))

    def post_options_confirmed(self, payload):
        """主线程 POST /api/options；辅助线程等发布后回显 progress.options_rev。"""
        start = len(self.node.options_pub.messages)
        box = {}

        def echo():
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                if len(self.node.options_pub.messages) > start:
                    try:
                        msg = json.loads(self.node.options_pub.messages[-1].data)
                    except Exception:                # noqa: BLE001
                        time.sleep(0.005)
                        continue
                    box['msg'] = msg
                    self.deliver_echo(msg)
                    return
                time.sleep(0.005)

        helper = threading.Thread(target=echo, daemon=True)
        helper.start()
        resp = self.post_options(payload)
        helper.join(2.0)
        return resp, box.get('msg')

    def upload(self, data=b'RIFFxxxx', filename='sample.wav',
               mime='audio/wav'):
        return self.client.post(
            '/api/voice',
            data={'file': (io.BytesIO(data), filename, mime)},
            content_type='multipart/form-data')

    def wait_job_done(self, timeout=5.0):
        return self.wait_until(
            lambda: not self.server._search_job_snapshot()['running'], timeout)

    def test_node_has_options_publisher_and_unknown_status_by_default(self):
        self.assertIn('/search/options', self.node._publishers)
        self.assertEqual(self.node.options_pub.topic, '/search/options')
        self.assertFalse(self.node.start_parameter_services)
        # progress 尚无生效字段：不得把默认/请求值冒充生效值
        self.assertEqual(self.status()['search_options'], {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': False,
        })
        self.assertEqual(self.node.options_pub.messages, [])
        self.assertEqual(self.status()['state'], 'IDLE')

    def test_post_options_waits_for_confirmation_and_never_triggers_search(self):
        resp, msg = self.post_options_confirmed(
            {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
        body = resp.get_json()
        self.assertTrue(body['ok'])
        self.assertTrue(body['confirmed'])
        self.assertEqual(body['options'],
                         {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(body['revision'], msg['rev'])
        self.assertEqual(msg, {'mode': 'in_view', 'scan_in_place': True,
                               'rev': body['revision']})
        self.assertEqual(self.published_options(), [msg])
        for attr in ('abort_pub', 'reset_pub', 'mode_pub', 'query_pub',
                     'waypoint_cmd_pub'):
            self.assertEqual(getattr(self.node, attr).messages, [], attr)
        job = self.server._search_job_snapshot()
        self.assertEqual(job['state'], 'idle')
        self.assertFalse(job['running'])
        self.assertIsNone(self.server._VOICE_PROC)
        st = self.status()
        self.assertEqual(st['search_options'], {
            'mode': 'in_view', 'scan_in_place': True,
            'confirmed': True, 'revision': body['revision'], 'pending': False,
        })
        self.assertFalse(st['estop'])
        self.assertEqual(st['state'], 'IDLE')
        self.assertIsNone(self.server._OPTIONS_PENDING,
                          '确认成功后 pending 必须清空')
        # 再次完整下发（幂等，不触发；rev 继续递增）
        resp2, msg2 = self.post_options_confirmed(
            {'mode': 'waypoint', 'scan_in_place': False})
        self.assertEqual(resp2.status_code, 200)
        self.assertGreater(msg2['rev'], body['revision'])
        self.assertEqual(resp2.get_json()['revision'], msg2['rev'])
        self.assertEqual(self.status()['search_options']['mode'], 'waypoint')

    def test_partial_payload_merges_with_progress_effective_options(self):
        resp, msg = self.post_options_confirmed(
            {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 200)
        resp, msg = self.post_options_confirmed({'scan_in_place': False})
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json()['options'],
                         {'mode': 'in_view', 'scan_in_place': False})
        self.assertGreater(msg['rev'], 1)
        resp, msg = self.post_options_confirmed({'mode': 'waypoint'})
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json()['options'],
                         {'mode': 'waypoint', 'scan_in_place': False})
        self.assertEqual(self.status()['search_options'], {
            'mode': 'waypoint', 'scan_in_place': False,
            'confirmed': True, 'revision': msg['rev'], 'pending': False,
        })

    def test_invalid_payloads_return_400_without_publishing_or_changing_rev(self):
        bads = [
            'not json', '[]', '[1, 2]', '"in_view"', '42', 'null', '{}',
            json.dumps({'mode': 'fly', 'scan_in_place': False}),
            json.dumps({'mode': 'in_view', 'scan_in_place': 1}),
            json.dumps({'mode': 'in_view', 'scan_in_place': 'true'}),
            json.dumps({'mode': 'in_view', 'scan_in_place': None}),
            json.dumps({'mode': True, 'scan_in_place': False}),
            json.dumps({'mode': None, 'scan_in_place': False}),
        ]
        for payload in bads:
            resp = self.client.post(
                '/api/options', data=payload,
                content_type='application/json')
            self.assertEqual(resp.status_code, 400, payload)
            body = resp.get_json()
            self.assertFalse(body['ok'])
            self.assertTrue(body.get('error'))
        # 空请求体 / 非 JSON Content-Type
        self.assertEqual(self.client.post('/api/options').status_code, 400)
        self.assertEqual(self.client.post(
            '/api/options', data='mode=in_view',
            content_type='text/plain').status_code, 400)
        self.assertEqual(self.node.options_pub.messages, [])
        self.assertEqual(self.server._OPTIONS_REV, 0)
        self.assertIsNone(self.server._OPTIONS_PENDING)
        self.assertEqual(self.status()['search_options'], {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': False,
        })

    def test_status_search_options_only_from_progress_no_request_fallback(self):
        # 请求未确认（超时 504）：status 不得把请求值当生效值
        with mock.patch.object(self.server, 'OPTIONS_CONFIRM_TIMEOUT_S', 0.05):
            resp = self.post_options(
                {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 504)
        rev = resp.get_json()['revision']
        st = self.status()['search_options']
        self.assertEqual(st, {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': True,
        })
        # progress 回显生效字段 + rev → confirmed，pending 清除
        self.deliver_progress(json.dumps({
            'state': 'IDLE', 'task_id': 1,
            'search_mode': 'waypoint', 'scan_in_place': False,
            'options_rev': rev, 'result': '',
        }))
        self.assertEqual(self.status()['search_options'], {
            'mode': 'waypoint', 'scan_in_place': False,
            'confirmed': True, 'revision': rev, 'pending': False,
        })
        # 旧版/缺失字段的 progress：mode/scan/revision 为 null、confirmed=false，
        # 不回退到任何请求值
        self.deliver_progress(json.dumps({'state': 'IDLE'}))
        self.assertEqual(self.status()['search_options'], {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': False,
        })
        # 有生效字段但没有 options_rev（旧版）→ confirmed=true, revision=null
        self.deliver_progress(json.dumps({
            'state': 'IDLE', 'search_mode': 'in_view', 'scan_in_place': True,
        }))
        self.assertEqual(self.status()['search_options'], {
            'mode': 'in_view', 'scan_in_place': True,
            'confirmed': True, 'revision': None, 'pending': False,
        })
        # 非法字段 → 对应项 null
        self.deliver_progress(json.dumps({
            'state': 'IDLE', 'search_mode': 'bogus',
            'scan_in_place': 'yes', 'options_rev': 'x',
        }))
        self.assertEqual(self.status()['search_options'], {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': False,
        })
        # progress 解析失败（{}）→ 未知
        self.deliver_progress('')
        self.assertEqual(self.status()['search_options'], {
            'mode': None, 'scan_in_place': None,
            'confirmed': False, 'revision': None, 'pending': False,
        })

    def test_timeout_504_keeps_old_effective_blocks_search_voice_then_late_confirm_unblocks(self):
        # 先有已确认的旧生效值 waypoint/false rev=3
        self.deliver_progress(json.dumps({
            'state': 'IDLE', 'search_mode': 'waypoint',
            'scan_in_place': False, 'options_rev': 3,
        }))
        with mock.patch.object(self.server, 'OPTIONS_CONFIRM_TIMEOUT_S', 0.05):
            resp = self.post_options(
                {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 504)
        body = resp.get_json()
        self.assertFalse(body['ok'])
        self.assertFalse(body['confirmed'])
        self.assertEqual(
            body['error'],
            '搜索管理器未确认（服务未运行或任务进行中），选项未生效')
        rev = body['revision']
        self.assertEqual(rev, 4)
        self.assertEqual(self.published_options()[-1],
                         {'mode': 'in_view', 'scan_in_place': True,
                          'rev': rev})
        # 504 不得改旧生效值；pending=true
        st = self.status()['search_options']
        self.assertEqual(st, {
            'mode': 'waypoint', 'scan_in_place': False,
            'confirmed': True, 'revision': 3, 'pending': True,
        })
        # 未确认期间 /api/search 与 /api/voice 均 409、不启动 voice/不落盘
        self.write_voice_script('echo "目标词表: cup"\nexit 0\n')
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 409)
        body = resp.get_json()
        self.assertFalse(body['ok'])
        self.assertIn('搜索方式尚未确认，请稍候重试', body['error'])
        self.assertTrue(body.get('options_pending'))
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')
        self.assertIsNone(self.server._VOICE_PROC)
        resp = self.upload()
        self.assertEqual(resp.status_code, 409)
        body = resp.get_json()
        self.assertIn('搜索方式尚未确认，请稍候重试', body['error'])
        self.assertTrue(body.get('options_pending'))
        self.assertIsNone(self.server._VOICE_PROC)
        self.assertFalse(
            os.path.isdir(self.server.VOICE_UPLOAD_DIR) and
            os.listdir(self.server.VOICE_UPLOAD_DIR))
        # 迟到的 progress 回显 rev → 选项生效、pending 清除
        self.deliver_progress(json.dumps({
            'state': 'IDLE', 'search_mode': 'in_view',
            'scan_in_place': True, 'options_rev': rev,
        }))
        self.assertEqual(self.status()['search_options'], {
            'mode': 'in_view', 'scan_in_place': True,
            'confirmed': True, 'revision': rev, 'pending': False,
        })
        # 确认后 /api/search 允许；再确认 /api/voice 也允许
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
        self.assertTrue(self.wait_job_done(5.0))
        self.assertEqual(self.server._search_job_snapshot()['state'], 'ok')
        resp = self.upload(b'RIFF-a', 'a.wav', 'audio/wav')
        self.assertEqual(resp.status_code, 200, resp.get_data(as_text=True))
        self.assertTrue(self.wait_job_done(5.0))

    def test_newer_confirmed_options_supersede_timed_out_pending(self):
        with mock.patch.object(self.server, 'OPTIONS_CONFIRM_TIMEOUT_S', 0.05):
            resp = self.post_options(
                {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 504)
        first_rev = resp.get_json()['revision']
        self.assertTrue(self.status()['search_options']['pending'])
        resp, msg = self.post_options_confirmed(
            {'mode': 'waypoint', 'scan_in_place': False})
        self.assertEqual(resp.status_code, 200)
        self.assertGreater(msg['rev'], first_rev)
        st = self.status()['search_options']
        self.assertEqual(st['mode'], 'waypoint')
        self.assertEqual(st['confirmed'], True)
        self.assertFalse(st['pending'])
        self.assertEqual(st['revision'], msg['rev'])
        self.assertIsNone(self.server._OPTIONS_PENDING)

    def test_running_task_returns_409_without_publishing_or_bumping_rev(self):
        with self.server.LOCK:
            self.server.STATE['state'] = 'NAV'
        resp = self.post_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(resp.get_json(), {
            'ok': False,
            'error': '任务进行中，不能修改搜索方式',
            'busy': True,
        })
        self.assertEqual(self.node.options_pub.messages, [])
        self.assertEqual(self.server._OPTIONS_REV, 0)
        self.assertIsNone(self.server._OPTIONS_PENDING)

        # /search/state 仍 IDLE 但 progress 已进入 SCAN：同样拒绝
        with self.server.LOCK:
            self.server.STATE['state'] = 'IDLE'
            self.server.STATE['progress'] = {'state': 'SCAN'}
        resp = self.post_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(self.node.options_pub.messages, [])

        # 语音识别任务 running（search_manager 仍 IDLE）：同样拒绝
        with self.server.LOCK:
            self.server.STATE['progress'] = {}
        with self.server.SEARCH_LOCK:
            self.server.SEARCH_JOB.update({
                'id': 7, 'state': 'running', 'running': True,
                'source': 'web_voice',
            })
        resp = self.post_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(self.node.options_pub.messages, [])
        self.assertEqual(self.server._OPTIONS_REV, 0)
        self.assertIsNone(self.server._OPTIONS_PENDING)

    def test_estop_latched_allows_setting_without_trigger_or_clearing_latch(self):
        with self.server.LOCK:
            self.server.STATE['estop'] = True
        resp, msg = self.post_options_confirmed(
            {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 200)
        self.assertEqual(resp.get_json()['confirmed'], True)
        self.assertEqual(self.published_options(), [msg])
        st = self.status()
        self.assertTrue(st['estop'])
        self.assertEqual(st['state'], 'IDLE')
        self.assertEqual(st['search_options'], {
            'mode': 'in_view', 'scan_in_place': True,
            'confirmed': True, 'revision': msg['rev'], 'pending': False,
        })
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')
        for attr in ('abort_pub', 'reset_pub', 'mode_pub', 'query_pub'):
            self.assertEqual(getattr(self.node, attr).messages, [], attr)

    def test_estop_priority_over_pending_options_on_search_and_voice(self):
        with mock.patch.object(self.server, 'OPTIONS_CONFIRM_TIMEOUT_S', 0.05):
            resp = self.post_options(
                {'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 504)
        self.assertTrue(self.status()['search_options']['pending'])
        with self.server.LOCK:
            self.server.STATE['estop'] = True
        self.write_voice_script('exit 0\n')
        resp = self.client.post('/api/search')
        self.assertEqual(resp.status_code, 409)
        self.assertEqual(resp.get_json(), {
            'ok': False,
            'error': '急停锁存中，需先复位',
            'estop': True,
        })
        self.assertEqual(self.server._search_job_snapshot()['state'], 'idle')
        resp = self.upload()
        self.assertEqual(resp.status_code, 409)
        body = resp.get_json()
        self.assertEqual(body['error'], '急停锁存中，需先复位')
        self.assertTrue(body.get('estop'))
        self.assertIsNone(self.server._VOICE_PROC)

    def test_node_not_ready_returns_500_without_publishing_or_bumping_rev(self):
        self.server.NODE = None
        resp = self.post_options({'mode': 'in_view', 'scan_in_place': True})
        self.assertEqual(resp.status_code, 500)
        self.assertFalse(resp.get_json()['ok'])
        self.assertEqual(self.node.options_pub.messages, [])
        self.assertEqual(self.server._OPTIONS_REV, 0)
        self.assertIsNone(self.server._OPTIONS_PENDING)


class WebServicesTests(WebBackendTestBase):
    """服务/执行端状态聚合（/api/status.services）：心跳、超时、坏 JSON、判定与提示。"""

    # ------------------------------------------------------------ helpers
    def bridge_payload(self, **overrides):
        base = {
            'online': True, 'armed': False, 'claimed': False,
            'enable_motion': True, 'dry_run': False, 'state_code': 100,
            'state_ok': True, 'state_fault': False,
            'health_ok': True, 'health_fault': False,
            'estop': False, 'halted': False, 'reason': 'idle',
        }
        base.update(overrides)
        return base

    def servo_payload(self, **overrides):
        base = {
            'online': True, 'authorized': False, 'estop': False,
            'halted': False, 'enable': True, 'dry_run': False,
            'state': 'INIT', 'reason': 'idle',
        }
        base.update(overrides)
        return base

    def deliver_status(self, topic, payload):
        data = payload if isinstance(payload, str) else json.dumps(payload)
        self.node.deliver(topic, stubs.String(data=data))

    def bridge_status(self, **overrides):
        self.deliver_status('/go2/bridge/status',
                            self.bridge_payload(**overrides))

    def servo_status(self, **overrides):
        self.deliver_status('/go2/servo/status',
                            self.servo_payload(**overrides))

    def set_fresh_wsl(self, nav2_cmds=None):
        """模拟 detector/mux/search_manager 心跳新鲜 + Nav2 进程齐全。"""
        now = time.monotonic()
        with self.server.LOCK:
            self.server.STATE.update({
                'detector_at': now,
                'mux_at': now,
                'search_manager_at': now,
            })
        if nav2_cmds is None:
            nav2_cmds = list(self.server.NAV2_PROC_PATTERNS)
        patcher = mock.patch.object(
            self.server, '_proc_cmdlines', return_value=list(nav2_cmds))
        patcher.start()
        self.addCleanup(patcher.stop)
        self.server._reset_service_caches()

    def services(self):
        st = self.status()
        self.assertIn('services', st)
        return st['services']

    @staticmethod
    def codes(services):
        return {b.get('code') for b in services.get('blockers', [])}

    @staticmethod
    def blocker(services, code):
        for item in services.get('blockers', []):
            if item.get('code') == code:
                return item
        return None

    # ------------------------------------------------------------ 基础结构
    def test_status_has_services_and_subscriptions_without_heartbeats(self):
        for topic in ('/go2/bridge/status', '/go2/servo/status'):
            self.assertIn(topic, self.node._subscriptions)
        st = self.status()
        self.assertIn('mode', st)
        self.assertIn('services', st)
        s = st['services']
        for key in ('ready', 'actuators_ready', 'all_ready',
                    'blockers', 'hints', 'wsl', 'jetson'):
            self.assertIn(key, s)
        # 从未收到状态心跳 → 执行端离线（不是在线）
        self.assertIs(s['jetson']['bridge']['online'], False)
        self.assertEqual(s['jetson']['bridge']['heartbeat'], 'missing')
        self.assertTrue(s['jetson']['bridge']['error'])
        self.assertIs(s['jetson']['servo']['online'], False)
        self.assertEqual(s['jetson']['servo']['heartbeat'], 'missing')
        # WSL 侧未收到话题 → 离线；web 自身在线
        self.assertIs(s['wsl']['detector']['online'], False)
        self.assertIs(s['wsl']['cmd_vel_mux']['online'], False)
        self.assertIs(s['wsl']['search_manager']['online'], False)
        self.assertIs(s['wsl']['web']['online'], True)
        # 探测在测试中默认关闭：推流/相机为未知，不得写成在线
        self.assertIsNone(s['jetson']['debug_stream']['online'])
        self.assertIs(s['jetson']['debug_stream']['checked'], False)
        self.assertIsNone(s['jetson']['camera']['online'])
        self.assertIs(s['ready'], False)
        self.assertIs(s['all_ready'], False)
        self.assertIn('bridge_offline', self.codes(s))
        self.assertIn('servo_offline', self.codes(s))
        self.assertIn('detector_offline', self.codes(s))
        self.assertIn('mux_offline', self.codes(s))
        self.assertIn('search_manager_offline', self.codes(s))
        bridge_blk = self.blocker(s, 'bridge_offline')
        self.assertIn('狗不会动', bridge_blk['message'])
        self.assertIn('run_jetson_stack.sh', bridge_blk.get('hint', ''))

    def test_ready_and_all_ready_when_heartbeats_ok_idle_armed_false(self):
        self.set_fresh_wsl()
        self.bridge_status()
        self.servo_status()
        s = self.services()
        self.assertIs(s['ready'], True)
        self.assertIs(s['actuators_ready'], True)
        self.assertIs(s['all_ready'], True)
        self.assertEqual(s['blockers'], [])
        b = s['jetson']['bridge']
        self.assertIs(b['online'], True)
        self.assertEqual(b['heartbeat'], 'ok')
        self.assertIs(b['armed'], False)
        self.assertIs(b['claimed'], False)
        self.assertEqual(b['state_code'], 100)
        self.assertIs(b['state_ok'], True)
        self.assertIs(b['health_ok'], True)
        self.assertIs(b['enable_motion'], True)
        self.assertIs(b['dry_run'], False)
        self.assertEqual(b['reason'], 'idle')
        sv = s['jetson']['servo']
        self.assertIs(sv['online'], True)
        self.assertIs(sv['authorized'], False)
        self.assertIs(sv['enable'], True)
        self.assertEqual(sv['state'], 'INIT')
        for name in ('detector', 'cmd_vel_mux', 'search_manager', 'web'):
            self.assertIs(s['wsl'][name]['online'], True, name)
        self.assertIs(s['wsl']['nav2']['online'], True)
        # IDLE 下 armed/authorized=false 属正常：不产生故障 blocker，只给出等待授权提示
        messages = ' '.join(b.get('message', '') for b in s['blockers'])
        self.assertNotIn('armed', messages)
        self.assertNotIn('authorized', messages)
        hints = ' '.join(s['hints'])
        self.assertIn('等待任务授权', hints)
        self.assertIn('armed=false', hints)
        self.assertIn('正常', hints)

    # ------------------------------------------------------------ 心跳超时/缺失/坏 JSON
    def test_stale_actuator_heartbeat_marks_offline(self):
        self.set_fresh_wsl()
        self.bridge_status()
        self.servo_status()
        self.assertTrue(self.services()['ready'])

        with self.server.LOCK:
            self.server.STATE['bridge_status']['at'] = (
                time.monotonic() - (self.server.ACTUATOR_STATUS_STALE_S + 1.0))
        s = self.services()
        b = s['jetson']['bridge']
        self.assertIs(b['online'], False)
        self.assertEqual(b['heartbeat'], 'stale')
        self.assertIsNotNone(b['age_s'])
        self.assertGreater(b['age_s'], self.server.ACTUATOR_STATUS_STALE_S)
        self.assertIn('超时', b['error'])
        self.assertIs(s['jetson']['servo']['online'], True)
        self.assertIs(s['ready'], False)
        self.assertIs(s['all_ready'], False)
        self.assertIn('bridge_offline', self.codes(s))

        # 恢复 bridge，令 servo 超时 → servo 离线
        self.bridge_status()
        with self.server.LOCK:
            self.server.STATE['servo_status']['at'] = (
                time.monotonic() - (self.server.ACTUATOR_STATUS_STALE_S + 1.0))
        s = self.services()
        self.assertIs(s['jetson']['bridge']['online'], True)
        self.assertIs(s['jetson']['servo']['online'], False)
        self.assertEqual(s['jetson']['servo']['heartbeat'], 'stale')
        self.assertIs(s['ready'], False)
        self.assertIn('servo_offline', self.codes(s))

    def test_missing_servo_heartbeat_offline_even_with_bridge(self):
        self.set_fresh_wsl()
        self.bridge_status()
        s = self.services()
        self.assertIs(s['jetson']['bridge']['online'], True)
        self.assertIs(s['jetson']['servo']['online'], False)
        self.assertEqual(s['jetson']['servo']['heartbeat'], 'missing')
        self.assertIs(s['ready'], False)
        self.assertIn('servo_offline', self.codes(s))

    def test_bad_json_status_is_offline_with_error_not_500(self):
        self.deliver_status('/go2/bridge/status', 'not json')
        self.deliver_status('/go2/servo/status', '[1, 2, 3]')
        s = self.services()                     # HTTP 200
        self.assertIs(s['jetson']['bridge']['online'], False)
        self.assertEqual(s['jetson']['bridge']['heartbeat'], 'invalid')
        self.assertIn('JSON', s['jetson']['bridge']['error'])
        self.assertIs(s['jetson']['servo']['online'], False)
        self.assertEqual(s['jetson']['servo']['heartbeat'], 'invalid')
        self.assertIn('JSON', s['jetson']['servo']['error'])
        self.assertIs(s['ready'], False)

        # 合法 JSON 但缺少 online=true / 自报 online=false → 仍视为离线
        self.deliver_status('/go2/bridge/status', {'armed': True})
        s = self.services()
        self.assertIs(s['jetson']['bridge']['online'], False)
        self.assertIn('online', s['jetson']['bridge']['error'])
        self.deliver_status('/go2/bridge/status',
                            {'online': False, 'enable_motion': True})
        s = self.services()
        self.assertIs(s['jetson']['bridge']['online'], False)
        self.assertIn('online=false', s['jetson']['bridge']['error'])

    # ------------------------------------------------------------ 执行端判定
    def test_non_agile_state_code_blocks_ready(self):
        self.set_fresh_wsl()
        self.bridge_status(state_code=1001, state_ok=False,
                           state_fault=False, reason='idle')
        self.servo_status()
        s = self.services()
        self.assertIs(s['ready'], False)
        self.assertIs(s['all_ready'], False)
        self.assertIn('bridge_state_not_ready', self.codes(s))
        blk = self.blocker(s, 'bridge_state_not_ready')
        self.assertIn('state_code=1001', blk['message'])
        self.assertIn('非 Agile', blk['message'])
        self.assertIn('拒绝 Move', blk['message'])
        self.assertIn('check_go2_state.py', blk.get('hint', ''))

        # require_agile_state=false（state_ok=true）：不阻塞但给出非 Agile 提示
        self.bridge_status(state_code=1001, state_ok=True,
                           state_fault=False, reason='idle')
        s = self.services()
        self.assertIs(s['ready'], True)
        self.assertEqual(s['blockers'], [])
        self.assertTrue(any('state_code=1001' in h for h in s['hints']))

    def test_state_and_health_faults_estop_halted_blockers(self):
        cases = (
            ('state_fault', dict(state_fault=True, state_ok=False,
                                 reason='state_fault'),
             'bridge_state_fault', '/api/reset'),
            ('health_fault', dict(health_fault=True, health_ok=False,
                                  reason='health_fault'),
             'bridge_health_fault', '/api/reset'),
            ('estop', dict(estop=True, reason='estop'),
             'bridge_estop', '/api/reset'),
            ('halted', dict(halted=True, reason='halted'),
             'bridge_halted', '重启'),
        )
        for field, overrides, code, needle in cases:
            with self.subTest(case=field):
                self.set_fresh_wsl()
                self.bridge_status(**overrides)
                self.servo_status()
                s = self.services()
                self.assertIs(s['jetson']['bridge'][field], True)
                self.assertIs(s['ready'], False)
                self.assertIs(s['all_ready'], False)
                self.assertIn(code, self.codes(s))
                blk = self.blocker(s, code)
                self.assertIn(needle, blk['message'])
                if code in ('bridge_state_fault', 'bridge_health_fault',
                            'bridge_estop'):
                    self.assertIn('/api/reset', blk.get('hint', ''))
                if code == 'bridge_halted':
                    self.assertIn('重启', blk.get('hint', ''))

    def test_servo_faults_and_disable_dry_run_blockers(self):
        cases = (
            ('bridge', dict(enable_motion=False), 'bridge_disabled'),
            ('bridge', dict(dry_run=True), 'bridge_dry_run'),
            ('servo', dict(enable=False, reason='disabled'),
             'servo_disabled'),
            ('servo', dict(dry_run=True, reason='dry_run'), 'servo_dry_run'),
            ('servo', dict(estop=True), 'servo_estop'),
            ('servo', dict(halted=True), 'servo_halted'),
        )
        for which, overrides, code in cases:
            with self.subTest(which=which, code=code):
                self.set_fresh_wsl()
                self.bridge_status()
                self.servo_status()
                if which == 'bridge':
                    self.bridge_status(**overrides)
                else:
                    self.servo_status(**overrides)
                s = self.services()
                self.assertIs(s['ready'], False)
                self.assertIs(s['all_ready'], False)
                self.assertIn(code, self.codes(s))

        # enable_motion/dry_run 为真实阻塞：bridge 未使能时不显示“可动”
        self.set_fresh_wsl()
        self.bridge_status(enable_motion=False)
        self.servo_status()
        s = self.services()
        self.assertIs(s['ready'], False)
        self.assertIn('bridge_disabled', self.codes(s))

    # ------------------------------------------------------------ WSL 心跳 / Nav2
    def test_wsl_heartbeat_topics_update_status_and_block_all_ready(self):
        patcher = mock.patch.object(
            self.server, '_proc_cmdlines',
            return_value=list(self.server.NAV2_PROC_PATTERNS))
        patcher.start()
        self.addCleanup(patcher.stop)
        self.server._reset_service_caches()
        # 通过真实订阅回调更新心跳（stub 消息，不触碰真实 ROS）
        self.node.deliver('/target/state', stubs.Target(valid=False))
        self.node.deliver('/cmd_vel_mux', stubs.make_twist(0.0, 0.0, 0.0))
        self.node.deliver('/search/progress',
                          stubs.String(data='{"state": "IDLE"}'))
        with self.server.LOCK:
            for key in ('detector_at', 'mux_at', 'search_manager_at'):
                self.assertIn(key, self.server.STATE)
        self.bridge_status()
        self.servo_status()
        s = self.services()
        self.assertIs(s['wsl']['detector']['online'], True)
        self.assertIs(s['wsl']['cmd_vel_mux']['online'], True)
        self.assertIs(s['wsl']['search_manager']['online'], True)
        self.assertIs(s['wsl']['nav2']['online'], True)
        self.assertIs(s['ready'], True)
        self.assertIs(s['all_ready'], True)
        # /search/estop 也视为 search_manager 心跳
        with self.server.LOCK:
            self.server.STATE['search_manager_at'] = None
        self.node.deliver('/search/estop', stubs.Bool(False))
        with self.server.LOCK:
            self.assertIsNotNone(self.server.STATE['search_manager_at'])
        # 任一 WSL 心跳超时：执行端仍 ready，但 all_ready=false 且有 blocker
        for key, service, code in (
                ('mux_at', 'cmd_vel_mux', 'mux_offline'),
                ('detector_at', 'detector', 'detector_offline'),
                ('search_manager_at', 'search_manager',
                 'search_manager_offline')):
            with self.subTest(key=key):
                self.set_fresh_wsl()
                self.bridge_status()
                self.servo_status()
                with self.server.LOCK:
                    self.server.STATE[key] = (
                        time.monotonic()
                        - (self.server.SERVICE_HEARTBEAT_STALE_S + 1.0))
                s = self.services()
                self.assertIs(s['wsl'][service]['online'], False)
                self.assertIs(s['ready'], True)
                self.assertIs(s['all_ready'], False)
                self.assertIn(code, self.codes(s))

    def test_nav2_proc_scan_missing_and_unknown(self):
        self.set_fresh_wsl()
        self.bridge_status()
        self.servo_status()
        self.assertIs(self.services()['wsl']['nav2']['online'], True)

        # 缺少 Nav2 进程 → online=false 且列出缺失进程
        with mock.patch.object(self.server, '_proc_cmdlines',
                               return_value=['/usr/bin/python3 something_else']):
            self.server._reset_service_caches()
            s = self.services()
        nav2 = s['wsl']['nav2']
        self.assertIs(nav2['online'], False)
        self.assertEqual(set(nav2['missing']),
                         set(self.server.NAV2_PROC_PATTERNS))
        self.assertIn('nav2_offline', self.codes(s))
        self.assertIs(s['all_ready'], False)

        # 无法读取 /proc → online=null（未知），绝不能写成在线
        with mock.patch.object(self.server, '_proc_cmdlines',
                               side_effect=OSError('no /proc')):
            self.server._reset_service_caches()
            s = self.services()
        nav2 = s['wsl']['nav2']
        self.assertIsNone(nav2['online'])
        self.assertIs(nav2['checked'], False)
        blk = self.blocker(s, 'nav2_offline')
        self.assertIn('未知', blk['message'])
        self.assertIs(s['all_ready'], False)

    # ------------------------------------------------------------ 1314 探测 / 相机
    def test_stream_probe_camera_and_debug_stream_states(self):
        self.set_fresh_wsl()
        self.bridge_status()
        self.servo_status()
        url = self.server.STREAM_STATUS_URL

        # 探测关闭（测试默认）：未知，不阻塞也不写在线
        self.server.STREAM_PROBE_ENABLED = False
        self.server._reset_service_caches()
        s = self.services()
        self.assertIsNone(s['jetson']['debug_stream']['online'])
        self.assertIsNone(s['jetson']['camera']['online'])
        self.assertIs(s['all_ready'], True)

        self.server.STREAM_PROBE_ENABLED = True

        ok_payload = {
            'online': True, 'probed': True, 'url': url, 'error': '',
            'data': {'frames': 100, 'fps': 15.0, 'age_ms': 50.0},
        }
        with mock.patch.object(self.server, '_fetch_stream_status',
                               return_value=dict(ok_payload)):
            self.server._reset_service_caches()
            s = self.services()
        self.assertIs(s['jetson']['debug_stream']['online'], True)
        self.assertIs(s['jetson']['camera']['online'], True)
        self.assertEqual(s['jetson']['camera']['frames'], 100)
        self.assertIs(s['all_ready'], True)

        # 1314 在线但相机尚未出帧 → camera 离线 blocker
        no_frames = {
            'online': True, 'probed': True, 'url': url, 'error': '',
            'data': {'frames': 0, 'fps': 0.0, 'age_ms': 0.0},
        }
        with mock.patch.object(self.server, '_fetch_stream_status',
                               return_value=dict(no_frames)):
            self.server._reset_service_caches()
            s = self.services()
        self.assertIs(s['jetson']['debug_stream']['online'], True)
        self.assertIs(s['jetson']['camera']['online'], False)
        self.assertIn('camera_offline', self.codes(s))
        self.assertNotIn('debug_stream_offline', self.codes(s))
        self.assertIs(s['all_ready'], False)

        # 1314 不可达 → 推流离线 blocker；相机状态未知（不写在线）
        down = {
            'online': False, 'probed': True, 'url': url,
            'error': '探测失败：timed out', 'data': {},
        }
        with mock.patch.object(self.server, '_fetch_stream_status',
                               return_value=dict(down)):
            self.server._reset_service_caches()
            s = self.services()
        self.assertIs(s['jetson']['debug_stream']['online'], False)
        self.assertIsNone(s['jetson']['camera']['online'])
        self.assertIn('debug_stream_offline', self.codes(s))
        self.assertNotIn('camera_offline', self.codes(s))
        self.assertIs(s['all_ready'], False)
        blk = self.blocker(s, 'debug_stream_offline')
        self.assertIn('1314', blk['message'])

    # ------------------------------------------------------------ 容错
    def test_services_snapshot_exception_degrades_without_500(self):
        with mock.patch.object(self.server, '_services_snapshot',
                               side_effect=RuntimeError('boom')):
            st = self.status()               # HTTP 200
        s = st['services']
        self.assertIs(s['ready'], False)
        self.assertIs(s['all_ready'], False)
        self.assertEqual(s['blockers'][0]['code'], 'services_snapshot_failed')
        self.assertIn('boom', s['blockers'][0]['message'])
        self.assertIn('mode', st)

    def test_parse_status_json_tolerates_bad_values(self):
        parse = self.server._parse_status_json
        self.assertEqual(parse('{"online": true}'), ({'online': True}, ''))
        self.assertEqual(parse({'online': True}), ({'online': True}, ''))
        for bad in ('', '   ', None, 'not json', '{bad', '[]', 'null',
                    '42', '"str"'):
            data, err = parse(bad)
            self.assertIsNone(data, repr(bad))
            self.assertTrue(err, repr(bad))


if __name__ == '__main__':
    unittest.main()
