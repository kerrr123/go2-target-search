#!/usr/bin/env python3
"""Go2 搜索闭环 —— 网页端后端。

- 状态聚合：/search/mode /search/state /target/state /cmd_vel_mux
            /amcl_pose（map 系，优先）/utlidar/robot_pose（uslam 系，仅从未收到 AMCL 时回退）
            /search/progress /plan /target_query
- 服务/执行端状态：订阅 /go2/bridge/status 与 /go2/servo/status（String JSON，约 1Hz；
            超时/缺失/坏 JSON → offline），结合 /target/state、/cmd_vel_mux、
            /search/progress 心跳、/proc Nav2 进程扫描与可选 1314 /status 探测，
            聚合到 GET /api/status.services（只读；不提供启动/执行接口）
- 地图：~/go2slam/maps/go2_map.{yaml,pgm} → /map.png
- 触发：POST /api/search → 后台线程执行 voice.sh box.wav，结果回显在
        /api/status.search_job 与 /api/search/status；急停锁存中返回 409
- 网页语音输入：POST /api/voice → 接收浏览器上传的音频（multipart 字段 file，
        或 audio/* 原始 body），服务端命名保存到 ~/go2/voice_uploads/ 后交给 voice.sh。
        无需系统 ffmpeg：voice.py 经 faster-whisper 的 PyAV（av）解码，
        支持 wav / webm(opus) / ogg(opus) / mp3 / m4a(AAC)（已实测 decode_audio）。
        与 /api/search 共用 search_job / 进程组终止 / 超时 / 急停逻辑。
- 急停（C-07 锁存）：POST /api/stop → 连发 /search/abort 锁存、终止 voice.sh
        整个进程组、search_job 记 error/急停中止、再发 /search/mode=stop
- 复位：POST /api/reset → 连发 /search/reset 清锁存（不触发搜索）；
        锁存状态由 /search/estop（Bool）订阅到 STATE['estop'] / /api/status.estop
- 搜索方式：POST /api/options → 分配单调递增 rev 后发布 /search/options（String
        JSON：{"mode":...,"scan_in_place":...,"rev":int}），等待
        /search/progress.options_rev 回显确认（最多 1.5s）：确认 200 confirmed=true；
        超时 504 且不更新生效值；未确认请求期间 /api/search 与 /api/voice 返回 409。
        任务进行中 /api/options 409；不触发任务、不影响急停锁存；
        /api/status.search_options 只取 progress 的生效字段（缺失为 null/confirmed=false），
        不回退请求值；附带 pending / revision

运行（WSL）：
    bash ~/go2/run_web.sh
访问：
    http://192.168.123.20:8000   （或 localhost:8000，若 WSL 端口转发通）
"""
import json
import math
import os
import re
import signal
import subprocess
import threading
import time

from flask import Flask, jsonify, request, send_file
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from std_msgs.msg import Bool, Empty, String
from go2_interfaces.msg import Target

ROOT = os.path.dirname(os.path.abspath(__file__))
HOME = os.path.expanduser('~')
MAP_DIR = os.path.join(HOME, 'go2slam', 'maps')
MAP_YAML = os.path.join(MAP_DIR, 'go2_map.yaml')
MAP_PGM = os.path.join(MAP_DIR, 'go2_map.pgm')
MAP_PNG = '/tmp/go2_map.png'
MAP_PNG_ATOM = '/tmp/go2_map_atom.png'
WAYPOINTS_FILE = os.path.join(HOME, 'go2', 'waypoints.txt')
VOICE_SH = os.path.join(HOME, 'go2', 'voice.sh')
WAV_FILE = '/mnt/d/project/ros/go2/.tmp/box.wav'
# 网页语音输入（POST /api/voice）：上传音频保存目录与限制
VOICE_UPLOAD_DIR = os.path.join(HOME, 'go2', 'voice_uploads')
# 单个音频文件大小上限（字节，默认 10 MB；测试可用 GO2_VOICE_MAX_BYTES 或直接改常量）
try:
    VOICE_MAX_BYTES = max(1024, int(os.environ.get('GO2_VOICE_MAX_BYTES',
                                                   str(10 * 1024 * 1024))))
except (TypeError, ValueError):
    VOICE_MAX_BYTES = 10 * 1024 * 1024
# multipart 头部开销余量：整个请求体上限 = VOICE_MAX_BYTES + 该值
VOICE_BODY_SLACK = 256 * 1024
# 上传目录最多保留的文件数（超出按 mtime 删除最旧；失败不影响任务）
VOICE_MAX_FILES = 20
# 允许的音频扩展名 / Content-Type
VOICE_EXTS = ('wav', 'webm', 'ogg', 'mp3', 'm4a')
VOICE_MIME_TO_EXT = {
    'audio/wav': 'wav',
    'audio/x-wav': 'wav',
    'audio/wave': 'wav',
    'audio/vnd.wave': 'wav',
    'audio/webm': 'webm',
    'video/webm': 'webm',
    'audio/ogg': 'ogg',
    'audio/mpeg': 'mp3',
    'audio/mp3': 'mp3',
    'audio/mp4': 'm4a',
    'audio/x-m4a': 'm4a',
    'audio/m4a': 'm4a',
}
# application/octet-stream 无格式信息，允许（由文件名扩展名决定）
VOICE_ALLOWED_MIME = set(VOICE_MIME_TO_EXT) | {'application/octet-stream'}
# 词表持久化文件（另一任务写入；这里只读、容错，不存在则为空串）
TARGET_QUERY_FILE = os.path.join(HOME, 'go2', 'target_query.txt')
# 单次 voice.sh 的最长执行时间（秒），超时强制终止并记为失败
try:
    SEARCH_TIMEOUT_S = max(5.0, float(os.environ.get('GO2_SEARCH_TIMEOUT', '120')))
except (TypeError, ValueError):
    SEARCH_TIMEOUT_S = 120.0
# 任务回显的输出尾部上限：最多行数 / 最多字节数
SEARCH_TAIL_MAX_LINES = 20
SEARCH_TAIL_MAX_BYTES = 4096
# 位姿回退规则：一旦收到过 /amcl_pose（map 系），STATE['pose'] 永远保持
# AMCL 最后已知值，即使 AMCL 之后长时间不再发布也不会被 /utlidar/robot_pose
# （uslam 系，与 map 可能差 1–2 m）覆盖；lidar 仅在从未收到 AMCL 时用于初始化回退。
# 运行日志（start_search.sh 重定向到这些文件）
LOG_FILES = [
    ('search', '/tmp/search.log'),
    ('mux', '/tmp/mux.log'),
    ('detector', '/tmp/det.log'),
    ('nav2', '/tmp/nav2.log'),
    ('web', '/tmp/web.log'),
]

# ---------------------------------------------------------------------------
# 服务/执行端状态聚合（只读；不提供任何启动/执行接口，不做网络扫描）
# ---------------------------------------------------------------------------
# /go2/bridge/status 与 /go2/servo/status 由 Jetson 节点约 1 Hz 发布（String JSON）。
# 用 monotonic 记录最近接收时间；超过该秒数没收到（或 payload 自报 online=false /
# JSON 解析失败）即视为离线，避免旧数据冒充在线。
ACTUATOR_STATUS_STALE_S = 3.0
# WSL 侧服务心跳新鲜度阈值：detector 10Hz（/target/state）、mux 20Hz（/cmd_vel_mux）、
# search_manager ≥1Hz（/search/progress / /search/state / /search/estop）。
SERVICE_HEARTBEAT_STALE_S = 3.0
BRIDGE_STATUS_TOPIC = '/go2/bridge/status'
SERVO_STATUS_TOPIC = '/go2/servo/status'
# Jetson 1314 调试推流：可选 HTTP 只读探测（短超时 + 结果缓存，避免拖慢 /api/status）。
# 设为 GO2_WEB_PROBE_STREAM=0 可完全关闭；探测关闭/失败时显示“未知/离线”，绝不写成在线。
STREAM_STATUS_URL = os.environ.get(
    'GO2_STREAM_STATUS_URL', 'http://192.168.123.18:1314/status')
STREAM_PROBE_ENABLED = (
    os.environ.get('GO2_WEB_PROBE_STREAM', '1').strip().lower()
    not in ('0', 'false', 'off', 'no'))
STREAM_PROBE_TIMEOUT_S = 0.5
STREAM_PROBE_TTL_S = 2.0
STREAM_PROBE_MAX_BYTES = 8192
# 1314 /status 的 age_ms 为「最新相机帧时间戳到当前 ROS 时间」；frames>0 且足够新才算相机出帧。
CAMERA_FRAME_AGE_MAX_MS = 5000.0
# Nav2 进程检查（只读 /proc/*/cmdline；与 start_search.sh 的进程清单一致）。
NAV2_PROC_PATTERNS = (
    'nav2_controller/controller_server',
    'nav2_planner/planner_server',
    'nav2_bt_navigator/bt_navigator',
    'nav2_lifecycle_manager/lifecycle_manager',
    'nav2_amcl/amcl',
    'nav2_map_server/map_server',
)
NAV2_CACHE_TTL_S = 2.0
_NAV2_CACHE = {'at': None, 'result': None}
_NAV2_CACHE_LOCK = threading.Lock()


def _as_bool(value):
    """容错布尔：只接受真正的 bool 或明确的真假值，其余按 False。"""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        return value.strip().lower() in ('1', 'true', 'yes', 'on', 'y')
    return False


def _as_int_or_none(value):
    if isinstance(value, bool) or value is None:
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, float):
        return int(value) if value.is_integer() else None
    if isinstance(value, str):
        try:
            return int(value.strip())
        except ValueError:
            return None
    return None


def _as_float_or_none(value):
    if isinstance(value, bool) or value is None:
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(result):
        return None
    return result


def _age_since(at, now):
    """monotonic 时间戳 → 秒龄（非法/缺失为 None；负值钳到 0）。"""
    if at is None:
        return None
    try:
        at = float(at)
    except (TypeError, ValueError):
        return None
    return max(0.0, now - at)


def _parse_status_json(raw):
    """状态心跳消息容错解析：返回 (dict|None, error 文本)，绝不抛异常。"""
    if isinstance(raw, dict):
        return dict(raw), ''
    if raw is None:
        return None, '状态消息为空'
    if not isinstance(raw, str):
        raw = str(raw)
    if not raw.strip():
        return None, '状态消息为空'
    try:
        parsed = json.loads(raw)
    except (TypeError, ValueError) as exc:
        return None, '状态 JSON 解析失败: %s' % exc
    if not isinstance(parsed, dict):
        return None, '状态消息不是 JSON 对象'
    return parsed, ''


def _store_actuator_status(key, raw):
    """记录一条执行端状态心跳（时间戳用 monotonic；解析失败保存 error）。"""
    data, error = _parse_status_json(raw)
    now = time.monotonic()
    with LOCK:
        STATE[key] = {
            'data': data if isinstance(data, dict) else {},
            'at': now,
            'error': error,
        }


BRIDGE_STATUS_FIELDS = (
    ('armed', 'bool'),
    ('claimed', 'bool'),
    ('enable_motion', 'bool'),
    ('dry_run', 'bool'),
    ('state_code', 'int'),
    ('state_ok', 'bool'),
    ('state_fault', 'bool'),
    ('health_ok', 'bool'),
    ('health_fault', 'bool'),
    ('estop', 'bool'),
    ('halted', 'bool'),
    ('reason', 'str'),
)
SERVO_STATUS_FIELDS = (
    ('authorized', 'bool'),
    ('estop', 'bool'),
    ('halted', 'bool'),
    ('enable', 'bool'),
    ('dry_run', 'bool'),
    ('state', 'str'),
    ('reason', 'str'),
)


def _actuator_status_entry(key, fields, now):
    """执行端状态心跳 → /api/status.services 条目（超时/缺失/解析失败 → offline）。"""
    with LOCK:
        rec = STATE.get(key)
        rec = dict(rec) if isinstance(rec, dict) else {}
    at = rec.get('at')
    data = rec.get('data') if isinstance(rec.get('data'), dict) else {}
    error = str(rec.get('error') or '')
    age = _age_since(at, now)
    if at is None:
        heartbeat = 'missing'
        err = error or '尚未收到状态心跳（节点未运行或未发布）'
    elif error:
        heartbeat = 'invalid'
        err = error
    elif age is None or age > ACTUATOR_STATUS_STALE_S:
        heartbeat = 'stale'
        err = '状态心跳超时（%s > %.1fs）' % (
            ('%.1fs' % age) if age is not None else '未知',
            ACTUATOR_STATUS_STALE_S)
    else:
        heartbeat = 'ok'
        err = ''
    online = heartbeat == 'ok' and bool(_as_bool(data.get('online')))
    if heartbeat == 'ok' and not online:
        heartbeat = 'invalid'
        if data and 'online' in data and data.get('online') is False:
            err = '节点上报 online=false'
        else:
            err = '状态消息缺少 online=true'
    out = {
        'online': bool(online),
        'heartbeat': heartbeat,          # ok | stale | missing | invalid
        'age_s': round(age, 3) if age is not None else None,
        'error': err,
    }
    for name, kind in fields:
        value = data.get(name)
        if kind == 'bool':
            out[name] = _as_bool(value)
        elif kind == 'int':
            out[name] = _as_int_or_none(value)
        else:
            out[name] = '' if value is None else str(value)
    return out


def _heartbeat_entry(now, at, source):
    """WSL 侧服务心跳（/target/state、/cmd_vel_mux、/search/progress 等）→ 条目。"""
    age = _age_since(at, now)
    online = age is not None and age <= SERVICE_HEARTBEAT_STALE_S
    error = ''
    if at is None:
        error = '尚未收到 %s 消息（服务未运行？）' % source
    elif age is None or not online:
        error = '%s 心跳超时（%s > %.1fs）' % (
            source, ('%.1fs' % age) if age is not None else '未知',
            SERVICE_HEARTBEAT_STALE_S)
    return {
        'online': bool(online),
        'age_s': round(age, 3) if age is not None else None,
        'source': source,
        'error': error,
    }


def _proc_cmdlines():
    """只读扫描 /proc/*/cmdline（Linux）。失败抛异常，由调用方转为“未知”。"""
    cmds = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % name, 'rb') as f:
                raw = f.read(4096)
        except Exception:                        # noqa: BLE001
            continue
        if not raw:
            continue
        cmds.append(raw.replace(b'\x00', b' ').decode('utf-8',
                                                       errors='replace'))
    return cmds


def _nav2_status(now=None):
    """Nav2 进程状态（只读 /proc 扫描，结果缓存 NAV2_CACHE_TTL_S 秒）。

    online: True=全部必需进程存在；False=缺进程；None=无法检查（无法读取 /proc）。
    """
    if now is None:
        now = time.monotonic()
    with _NAV2_CACHE_LOCK:
        cached = _NAV2_CACHE.get('result')
        at = _NAV2_CACHE.get('at')
        if (isinstance(cached, dict) and at is not None
                and 0.0 <= (now - at) < NAV2_CACHE_TTL_S):
            return dict(cached)
    try:
        cmds = _proc_cmdlines()
    except Exception as exc:                     # noqa: BLE001
        result = {
            'online': None,
            'checked': False,
            'missing': [],
            'source': '/proc',
            'error': '无法读取 /proc：%s' % exc,
        }
    else:
        missing = [p for p in NAV2_PROC_PATTERNS
                   if not any(p in c for c in cmds)]
        result = {
            'online': len(missing) == 0,
            'checked': True,
            'missing': missing,
            'source': '/proc',
            'error': ('' if not missing
                      else '缺少 Nav2 进程：' + '、'.join(missing)),
        }
    with _NAV2_CACHE_LOCK:
        _NAV2_CACHE['at'] = now
        _NAV2_CACHE['result'] = dict(result)
    return dict(result)


def _fetch_stream_status():
    """一次性只读探测 Jetson 1314 /status（短超时；失败返回 online=false + error）。"""
    url = STREAM_STATUS_URL
    base = {'url': url, 'probed': True}
    if not url:
        return dict(base, online=None, error='未配置 1314 状态地址', data={})
    try:
        import urllib.request
        req = urllib.request.Request(
            url, headers={'Cache-Control': 'no-store'})
        with urllib.request.urlopen(req, timeout=STREAM_PROBE_TIMEOUT_S) as resp:
            code = int(getattr(resp, 'status', 200) or 200)
            raw = resp.read(STREAM_PROBE_MAX_BYTES)
        if code != 200:
            return dict(base, online=False, error='HTTP %s' % code, data={})
        data = json.loads((raw or b'').decode('utf-8', errors='replace'))
        if not isinstance(data, dict):
            raise ValueError('响应不是 JSON 对象')
    except Exception as exc:                     # noqa: BLE001
        return dict(base, online=False, error='探测失败：%s' % exc, data={})
    return dict(base, online=True, error='', data=data)


def _stream_probe_status(now):
    """/status 探测结果（TTL 缓存于 STATE['_stream_probe']；关闭探测时 online=None）。"""
    if not STREAM_PROBE_ENABLED:
        return {
            'online': None, 'probed': False, 'url': STREAM_STATUS_URL,
            'error': '已关闭 1314 HTTP 探测', 'data': {},
        }
    with LOCK:
        rec = STATE.get('_stream_probe')
    if isinstance(rec, dict):
        age = _age_since(rec.get('at'), now)
        cached = rec.get('result')
        if (isinstance(cached, dict) and age is not None
                and age <= STREAM_PROBE_TTL_S):
            return dict(cached)
    result = _fetch_stream_status()
    with LOCK:
        STATE['_stream_probe'] = {'at': now, 'result': dict(result)}
    return dict(result)


def _jetson_stream_services(now):
    """调试推流（1314 /status）与相机帧状态（未探测/不可达时为 None/False，不写在线）。"""
    probe = _stream_probe_status(now)
    data = probe.get('data') if isinstance(probe.get('data'), dict) else {}
    frames = _as_int_or_none(data.get('frames'))
    fps = _as_float_or_none(data.get('fps'))
    age_ms = _as_float_or_none(data.get('age_ms'))
    debug_stream = {
        'online': probe.get('online'),           # True / False / None(未知)
        'checked': bool(probe.get('probed')),
        'source': '1314 /status' if STREAM_STATUS_URL else '',
        'error': str(probe.get('error') or ''),
    }
    if probe.get('online') is True:
        camera_online = bool(
            frames is not None and frames > 0
            and age_ms is not None and 0.0 <= age_ms <= CAMERA_FRAME_AGE_MAX_MS)
        camera_error = ('' if camera_online else
                        '1314 /status 显示尚未收到有效相机帧（frames=%s age_ms=%s）'
                        % (frames, age_ms))
    elif probe.get('online') is False:
        # 1314 不可达时无法确认相机；不把未探测写成在线/离线
        camera_online = None
        camera_error = '1314 推流不可达，无法确认相机'
    else:
        camera_online = None
        camera_error = str(probe.get('error') or '未探测')
    camera = {
        'online': camera_online,
        'checked': bool(probe.get('probed')),
        'source': '1314 /status',
        'frames': frames,
        'fps': fps,
        'age_ms': age_ms,
        'error': camera_error,
    }
    return debug_stream, camera


def _reset_service_caches():
    """清空只读状态聚合缓存（测试/排障用；不影响 ROS 订阅）。"""
    with _NAV2_CACHE_LOCK:
        _NAV2_CACHE['at'] = None
        _NAV2_CACHE['result'] = None
    with LOCK:
        STATE.pop('_stream_probe', None)


def _services_snapshot(now=None):
    """聚合 WSL 服务 / Jetson 执行端 / 相机推流状态，供 GET /api/status.services。

    - ready：执行端是否“可动”（bridge 在线且无锁存、state+health 门通过、
      enable_motion=true dry_run=false，且 servo 在线且使能/非 dry_run）；IDLE 下
      armed=false 属正常，不计为故障。
    - all_ready：ready 且 blockers 为空（WSL 关键服务、Nav2、相机/推流也未报问题）。
    - blockers：字符串消息对象列表 [{'service','code','message','hint'}...]；hints：非阻塞提示。
    只读：不发布任何 ROS 话题、不执行 shell 命令；/proc 与 1314 探测均有缓存。
    """
    if now is None:
        now = time.monotonic()
    with LOCK:
        detector_at = STATE.get('detector_at')
        mux_at = STATE.get('mux_at')
        search_at = STATE.get('search_manager_at')
    detector = _heartbeat_entry(now, detector_at, '/target/state')
    mux = _heartbeat_entry(now, mux_at, '/cmd_vel_mux')
    search_manager = _heartbeat_entry(now, search_at, '/search/progress')
    web = {'online': True, 'age_s': 0.0, 'source': 'self', 'error': ''}
    nav2 = _nav2_status(now)
    bridge = _actuator_status_entry('bridge_status', BRIDGE_STATUS_FIELDS, now)
    servo = _actuator_status_entry('servo_status', SERVO_STATUS_FIELDS, now)
    debug_stream, camera = _jetson_stream_services(now)

    blockers = []
    hints = []

    def block(service, code, message, hint=''):
        item = {'service': service, 'code': code, 'message': message}
        if hint:
            item['hint'] = hint
        blockers.append(item)

    wsl_hint = ('启动 WSL 栈：bash ~/go2/start_search.sh'
                '（或 bash ~/go2/run_wsl_stack.sh）')
    if not detector['online']:
        block('detector', 'detector_offline',
              '检测器 detector 未运行/未上报（%s）'
              % (detector['error'] or '/target/state 无心跳'), wsl_hint)
    if not mux['online']:
        block('cmd_vel_mux', 'mux_offline',
              'cmd_vel_mux 未运行/未上报（速度仲裁与归零不可用，狗不会动）',
              wsl_hint)
    if not search_manager['online']:
        block('search_manager', 'search_manager_offline',
              'search_manager 未运行/未上报（无法触发/授权搜索任务）',
              wsl_hint)
    if nav2.get('online') is not True:
        if nav2.get('online') is False:
            message = 'Nav2 未运行或进程不完整'
            if nav2.get('missing'):
                message += '：缺少 ' + '、'.join(nav2['missing'])
        else:
            message = 'Nav2 状态未知（无法读取 /proc）'
        block('nav2', 'nav2_offline', message, wsl_hint)

    bridge_start = (
        'ssh unitree@192.168.123.18 "setsid nohup bash '
        '/home/unitree/go2_docker/run_jetson_stack.sh enable_camera:=false '
        'enable_servo:=false enable_motion:=true dry_run:=false '
        '> /tmp/bridge.log 2>&1 < /dev/null &"'
        '（或 bash ~/go2/start_search.sh 一键启动；先确认外部运动栈已停）')
    servo_start = (
        'ssh unitree@192.168.123.18 "setsid nohup bash '
        '/home/unitree/go2_docker/run_jetson_stack.sh enable_camera:=false '
        'enable_bridge:=false dry_run:=false > /tmp/servo.log 2>&1 '
        '< /dev/null &"（或 bash ~/go2/start_search.sh）')
    reset_hint = ('确认现场安全后点击「复位急停」/POST /api/reset'
                  '（发 /search/reset）；复位后仍需新的任务授权心跳')
    if not bridge['online']:
        block('bridge', 'bridge_offline',
              '执行端 bridge 未运行或未上报状态（狗不会动）', bridge_start)
    else:
        if bridge['estop']:
            block('bridge', 'bridge_estop',
                  '执行端 bridge 急停锁存：需复位（POST /api/reset 或 /search/reset）',
                  reset_hint)
        if bridge['halted']:
            block('bridge', 'bridge_halted',
                  '执行端 bridge 已锁死（halted）：/search/reset 不清除，需重启 bridge 节点',
                  '按「启动方法」重启 Jetson bridge（先停旧节点再执行 bridge 启动命令）')
        if bridge['state_fault']:
            block('bridge', 'bridge_state_fault',
                  '执行端 bridge 状态故障锁存：需复位（POST /api/reset 或 /search/reset）',
                  '确认 state_code=100（Jetson 上 python3 ~/go2_docker/check_go2_state.py）'
                  '后点击「复位急停」/POST /api/reset（发 /search/reset），并等待新的任务授权心跳')
        elif not bridge['state_ok']:
            code = bridge.get('state_code')
            if isinstance(code, int) and code != 100:
                message = 'state_code=%s 非 Agile（bridge 拒绝 Move）' % code
            else:
                message = '机器人状态未就绪/未上报（bridge 拒绝 Move）'
            block('bridge', 'bridge_state_not_ready', message,
                  '在 Jetson 上执行 python3 ~/go2_docker/check_go2_state.py '
                  '确认 state_code=100（Agile）；1001(Damping) 需先恢复站立')
        if bridge['health_fault']:
            block('bridge', 'bridge_health_fault',
                  '执行端 bridge 健康故障锁存：需复位（POST /api/reset 或 /search/reset）',
                  '检查电量/温度/姿态与 /lf/lowstate 是否在发；恢复后点击「复位急停」'
                  '/POST /api/reset（发 /search/reset）并等待新的任务授权心跳')
        elif not bridge['health_ok']:
            block('bridge', 'bridge_health_not_ready',
                  '执行端 bridge 健康数据未就绪（电量/温度/姿态超限或数据缺失，bridge 拒绝 Move）',
                  '查看 Jetson /tmp/bridge.log 的健康门日志与 /lf/lowstate 是否在发布')
        if not bridge['enable_motion']:
            block('bridge', 'bridge_disabled',
                  '执行端 bridge enable_motion=false：未使能，不会下发运动指令',
                  '按「启动方法」以 enable_motion:=true dry_run:=false 重启 Jetson bridge')
        if bridge['dry_run']:
            block('bridge', 'bridge_dry_run',
                  '执行端 bridge dry_run=true：只打印不真发（狗不会动）',
                  '按「启动方法」以 dry_run:=false 重启 Jetson bridge')

    if not servo['online']:
        block('servo', 'servo_offline',
              '执行端 servo 未运行或未上报状态（视觉伺服不可用）', servo_start)
    else:
        if servo['estop']:
            block('servo', 'servo_estop',
                  '执行端 servo 急停锁存：需复位（POST /api/reset 或 /search/reset）',
                  reset_hint)
        if servo['halted']:
            block('servo', 'servo_halted',
                  '执行端 servo 已锁死（halted）：/search/reset 不清除，需重启 servo 节点',
                  '按「启动方法」重启 Jetson servo（先停旧节点再执行 servo 启动命令）')
        if not servo['enable']:
            block('servo', 'servo_disabled',
                  '执行端 servo enable=false：不会输出速度',
                  '按「启动方法」以 enable:=true dry_run:=false 重启 Jetson servo')
        if servo['dry_run']:
            block('servo', 'servo_dry_run',
                  '执行端 servo dry_run=true：只打印不真发',
                  '按「启动方法」以 dry_run:=false 重启 Jetson servo')

    if debug_stream['online'] is False:
        block('debug_stream', 'debug_stream_offline',
              '调试推流 1314 未运行/不可达（网页检测画面不可用）',
              'Jetson 上启动：bash ~/go2_docker/jetson_stream.sh'
              '（或 bash ~/go2/start_search.sh 一键启动）')
    if camera['online'] is False:
        block('camera', 'camera_offline',
              '相机未出帧（1314 /status 显示 frames/age_ms 异常）',
              'Jetson 上启动相机：bash ~/go2_docker/run_jetson_stack.sh '
              'enable_bridge:=false enable_servo:=false（或 bash ~/go2/start_search.sh）')

    ready = bool(
        bridge['online'] and not bridge['estop'] and not bridge['halted']
        and not bridge['state_fault'] and not bridge['health_fault']
        and bridge['state_ok'] and bridge['health_ok']
        and bridge['enable_motion'] and not bridge['dry_run']
        and servo['online'] and not servo['estop'] and not servo['halted']
        and servo['enable'] and not servo['dry_run'])
    all_ready = bool(ready and not blockers)

    if all_ready:
        if bridge['armed']:
            hints.append('执行端正常且已 armed（%s）'
                         % (bridge.get('reason') or 'armed'))
        else:
            hints.append('执行端正常（等待任务授权）：IDLE 下 armed=false 属正常，'
                         '不会自动运动；触发搜索/任务授权后才会 armed')
    elif ready:
        hints.append('执行端本身可动；WSL 关键服务或相机/推流仍有未就绪项（见 blockers）')
    code = bridge.get('state_code')
    if (bridge['online'] and isinstance(code, int) and code != 100
            and bridge['state_ok'] and not bridge['state_fault']):
        hints.append('state_code=%s 非 Agile（当前未阻止桥接，但真机可能无法运动；'
                     '建议恢复 100）' % code)

    return {
        'stale_after_s': {
            'actuator': ACTUATOR_STATUS_STALE_S,
            'wsl_heartbeat': SERVICE_HEARTBEAT_STALE_S,
        },
        'ready': ready,              # 执行端是否可动（bridge+servo 门控）
        'actuators_ready': ready,
        'all_ready': all_ready,      # ready 且 blockers 为空
        'blockers': blockers,
        'hints': hints,
        'wsl': {
            'detector': detector,
            'cmd_vel_mux': mux,
            'search_manager': search_manager,
            'web': web,
            'nav2': nav2,
        },
        'jetson': {
            'bridge': bridge,
            'servo': servo,
            'camera': camera,
            'debug_stream': debug_stream,
        },
    }


def _read_target_query_file():
    """容错读取词表持久化文件作为初始值（只读，不写）。"""
    try:
        if os.path.exists(TARGET_QUERY_FILE):
            with open(TARGET_QUERY_FILE, 'r', encoding='utf-8',
                      errors='replace') as f:
                return f.read().strip()
    except Exception:                            # noqa: BLE001
        pass
    return ''


# 搜索方式（POST /api/options）：默认 waypoint/false，保持原有完整搜索行为
SEARCH_MODE_WAYPOINT = 'waypoint'
SEARCH_MODE_IN_VIEW = 'in_view'
SEARCH_MODES = (SEARCH_MODE_WAYPOINT, SEARCH_MODE_IN_VIEW)
DEFAULT_SEARCH_OPTIONS = {
    'mode': SEARCH_MODE_WAYPOINT,
    'scan_in_place': False,
}
# /search/options 确认：web 分配 rev 发布后，等待 /search/progress.options_rev
# 回显该 rev 才返回 200；最多等待 OPTIONS_CONFIRM_TIMEOUT_S 秒。
OPTIONS_CONFIRM_TIMEOUT_S = 1.5
OPTIONS_POLL_S = 0.02
# 搜索方式请求确认状态（独立锁）：
# _OPTIONS_REV      最近一次分配给 /search/options 的版本（服务端单调递增）
# _OPTIONS_PENDING  {'rev': int, 'options': {...}} 最新未确认请求；确认后清空
OPTIONS_LOCK = threading.Lock()
_OPTIONS_REV = 0
_OPTIONS_PENDING = None

STATE = {
    'mode': 'stop',
    'state': 'IDLE',
    'target': {'valid': False, 'label': '', 'score': 0.0,
               'distance_m': 0.0, 'dx_px': 0.0},
    'cmd_vel': {'vx': 0.0, 'vy': 0.0, 'wz': 0.0},
    'pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
    # 位姿来源：amcl（map 系，收到后一直优先）/ lidar（从未收到 AMCL 时的
    # uslam 回退）/ none
    'pose_source': 'none',
    'progress': {},             # /search/progress 最近一帧（JSON dict；无效为 {}）
    'plan': [],
    'waypoints': [],
    'query': _read_target_query_file(),
    # C-07：/search/estop（Bool）锁存状态；/api/stop 锁存，/api/reset 清除
    'estop': False,
    # 注意：不保存「请求过的搜索方式」；生效值只来自 /search/progress
}
LOCK = threading.Lock()
# 位姿状态（在 LOCK 内访问）：_AMCL_POSE_AT 记录首次收到 /amcl_pose 时的
# monotonic 时间；None=从未收到。它只用于标记「AMCL 已建立 map 系定位」，
# 不做任何过期覆盖（收到过就再也不允许 lidar 覆盖 STATE['pose']）。
_AMCL_POSE_AT = None

# 最近一次搜索任务（POST /api/search）的状态；独立锁，避免与状态订阅互锁
SEARCH_LOCK = threading.Lock()
# C-07：当前 voice.sh 子进程句柄（start_new_session=True，pgid=pid）；
# 以及被急停中止的任务 id（防止被杀线程的回调写回 ok/error 覆盖）。
_VOICE_PROC = None
_ABORTED_VOICE_JOBS = set()
SEARCH_JOB = {
    'id': 0,
    'state': 'idle',            # idle（尚未触发）| running | ok | error
    'running': False,
    'started_at': None,         # epoch 秒
    'finished_at': None,        # epoch 秒
    'exit_code': None,
    'message': '',
    'stdout_tail': '',
    'stderr_tail': '',
    'recognized_text': '',      # 从 voice.sh 输出解析的「识别结果: ...」
    'query': '',                # 从 voice.sh 输出解析的「目标词表: ...」
    # 任务音频来源：box.wav（固定文件）/ web_voice（网页上传）；idle 时为空串
    'source': '',
}


def _search_job_snapshot():
    with SEARCH_LOCK:
        return dict(SEARCH_JOB)


def _progress_snapshot():
    with LOCK:
        p = STATE.get('progress')
        return dict(p) if isinstance(p, dict) else {}


def _progress_search_options(progress):
    """只从 /search/progress 解析生效搜索方式与版本（绝不拿请求值冒充生效值）。

    返回 {'mode': 'waypoint'|'in_view'|None, 'scan_in_place': bool|None,
          'confirmed': bool, 'revision': int|None}。
    confirmed 仅当 progress 同时给出合法 search_mode 与 bool scan_in_place；
    revision 为 progress.options_rev（非负 int，缺失/非法为 None）。
    """
    mode = None
    scan = None
    revision = None
    if isinstance(progress, dict):
        m = progress.get('search_mode')
        if m in SEARCH_MODES:
            mode = m
        s = progress.get('scan_in_place')
        if isinstance(s, bool):
            scan = s
        r = progress.get('options_rev')
        if isinstance(r, int) and not isinstance(r, bool) and r >= 0:
            revision = r
    return {
        'mode': mode,
        'scan_in_place': scan,
        'confirmed': mode is not None and scan is not None,
        'revision': revision,
    }


def _options_pending_unconfirmed(progress=None):
    """是否存在「已请求但尚未确认」的 options（最新 rev 未被 progress 回显）。"""
    global _OPTIONS_PENDING
    with OPTIONS_LOCK:
        pending = dict(_OPTIONS_PENDING) if _OPTIONS_PENDING else None
    if pending is None:
        return False
    if progress is None:
        progress = _progress_snapshot()
    rev = _progress_search_options(progress)['revision']
    if rev is not None and rev >= pending.get('rev', 0):
        # progress 已到达/超过该版本：该请求已闭环
        with OPTIONS_LOCK:
            if (_OPTIONS_PENDING
                    and _OPTIONS_PENDING.get('rev') == pending.get('rev')):
                _OPTIONS_PENDING = None
        return False
    return True


def _search_options_status(progress=None):
    """GET /api/status.search_options 形状（生效值只来自 progress）。"""
    if progress is None:
        progress = _progress_snapshot()
    out = _progress_search_options(progress)
    out['pending'] = _options_pending_unconfirmed(progress)
    return out


def _options_unconfirmed_response():
    """options 请求未确认时 /api/search 与 /api/voice 共用的 409 响应。"""
    if not _options_pending_unconfirmed():
        return None
    return {
        'ok': False,
        'error': '搜索方式尚未确认，请稍候重试',
        'options_pending': True,
    }, 409


def _parse_search_options_payload(data, current):
    """校验并合并 POST /api/options 的 JSON 请求体，返回 (options, error)。

    允许只给 mode 或 scan_in_place（省略字段沿用 current 的生效值）；
    两者都不给、或任一字段类型/取值非法 → error；未知字段忽略。
    """
    if not isinstance(data, dict):
        return None, '请求体需要 JSON 对象'
    if 'mode' not in data and 'scan_in_place' not in data:
        return None, '至少需要 mode 或 scan_in_place'
    opts = dict(current)
    if 'mode' in data:
        mode = data.get('mode')
        if not isinstance(mode, str) or mode not in SEARCH_MODES:
            return None, 'mode 只允许 waypoint 或 in_view'
        opts['mode'] = mode
    if 'scan_in_place' in data:
        scan = data.get('scan_in_place')
        if not isinstance(scan, bool):
            return None, 'scan_in_place 必须是 true/false'
        opts['scan_in_place'] = scan
    return opts, None


def _search_options_busy():
    """是否有搜索任务进行中（search_manager 非 IDLE 或 voice 识别任务 running）。"""
    with LOCK:
        state = str(STATE.get('state', 'IDLE') or 'IDLE').upper()
        progress = STATE.get('progress')
        pstate = ''
        if isinstance(progress, dict):
            pstate = str(progress.get('state', '') or '').upper()
    with SEARCH_LOCK:
        job_running = (bool(SEARCH_JOB.get('running'))
                       or SEARCH_JOB.get('state') == 'running')
    return state != 'IDLE' or pstate not in ('', 'IDLE') or job_running


def _pose_fields(pose):
    """geometry_msgs Pose → {'x','y','yaw'}（yaw 弧度）。"""
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return {
        'x': float(pose.position.x),
        'y': float(pose.position.y),
        'yaw': float(yaw),
    }


_ANSI_RE = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')


def _strip_ansi(text):
    return _ANSI_RE.sub('', text or '')


def _tail_text(text, max_lines=SEARCH_TAIL_MAX_LINES,
               max_bytes=SEARCH_TAIL_MAX_BYTES):
    """截取输出尾部：最多 max_lines 行 / max_bytes 字节（UTF-8）。"""
    text = (text or '').replace('\r\n', '\n').replace('\r', '\n')
    lines = [ln for ln in text.split('\n') if ln.strip()]
    if len(lines) > max_lines:
        lines = lines[-max_lines:]
    out = '\n'.join(lines)
    raw = out.encode('utf-8', errors='replace')
    if len(raw) > max_bytes:
        out = raw[-max_bytes:].decode('utf-8', errors='replace')
    return out


def _extract_field(text, pattern):
    """取最后一个非空匹配（voice.sh 输出里「识别结果: ...」「目标词表: ...」）。"""
    value = ''
    for m in re.finditer(pattern, text or ''):
        v = (m.group(1) or '').strip()
        if v:
            value = v
    return value


def _error_detail(err_text, out_text):
    """失败时挑一条最有信息量的输出行作为原因。"""
    lines = [ln.strip() for ln in (err_text + '\n' + out_text).split('\n')
             if ln.strip()]
    for ln in reversed(lines):
        if any(k in ln for k in ('解析失败', '没从这句话里解析出', 'Traceback',
                                 'Error', 'Exception', '不存在', '失败')):
            return ln[:200]
    return lines[-1][:200] if lines else ''


def _finish_search_job(job_id, state, exit_code, message,
                       stdout='', stderr='', recognized='', query=''):
    with SEARCH_LOCK:
        if SEARCH_JOB.get('id') != job_id:
            return
        if job_id in _ABORTED_VOICE_JOBS:
            # 急停中止的任务：状态已由 /api/stop 定格为 error，线程结束不再覆盖
            return
        SEARCH_JOB.update({
            'state': state,
            'running': False,
            'finished_at': time.time(),
            'exit_code': exit_code,
            'message': message[:500],
            'stdout_tail': _tail_text(stdout),
            'stderr_tail': _tail_text(stderr),
            'recognized_text': recognized[:1000],
            'query': query[:1000],
        })


def _voice_limit_text():
    """把 VOICE_MAX_BYTES 格式化成可读文案（如 10 MB）。"""
    size = int(VOICE_MAX_BYTES)
    if size % (1024 * 1024) == 0:
        return '%d MB' % (size // (1024 * 1024))
    if size % 1024 == 0:
        return '%d KB' % (size // 1024)
    return '%d 字节' % size


def _busy_search_response(snap):
    """已是 running 时的 409 响应体（/api/search 与 /api/voice 共用）。"""
    return {
        'ok': False,
        'busy': True,
        'running': True,
        'message': '已有搜索任务在执行',
        'error': '已有搜索任务在执行',
        'search_job': snap,
    }


def _voice_ext(filename, content_type):
    """校验上传音频的扩展名 / Content-Type，返回 (ext, error)。

    - 扩展名白名单：wav / webm / ogg / mp3 / m4a；
    - Content-Type 白名单见 VOICE_MIME_TO_EXT（允许 application/octet-stream，
      由扩展名决定）；带参数（如 audio/webm;codecs=opus）先去掉参数；
    - 文件名只是用来取扩展名，绝不用于生成服务端保存路径；
    - 没有扩展名时可由 Content-Type 推断；两者都有且不一致时拒绝。
    """
    ctype = (content_type or '').split(';')[0].strip().lower()
    ext = ''
    if filename:
        base = str(filename).replace('\\', '/').rsplit('/', 1)[-1]
        if '.' in base:
            ext = base.rsplit('.', 1)[-1].lower()
    if ext and ext not in VOICE_EXTS:
        return None, '不支持的音频格式：仅支持 %s' % ' / '.join(VOICE_EXTS)
    if ctype and ctype not in VOICE_ALLOWED_MIME:
        return None, '不支持的音频 Content-Type：%s' % ctype
    if not ext:
        ext = VOICE_MIME_TO_EXT.get(ctype, '')
        if not ext:
            return None, ('无法识别音频格式：请上传 wav / webm / ogg / mp3 / m4a '
                          '文件（文件名需带扩展名）')
    else:
        mime_ext = VOICE_MIME_TO_EXT.get(ctype)
        if mime_ext and mime_ext != ext:
            return None, '文件扩展名与 Content-Type 不一致'
    return ext, None


def _save_voice_upload(data, ext):
    """保存上传音频：文件名只由服务端生成 voice_<epoch_ms>.<ext>。

    返回 (path, basename)；用 O_EXCL（'xb'）避免并发覆盖同名文件。
    """
    os.makedirs(VOICE_UPLOAD_DIR, exist_ok=True)
    stamp = int(time.time() * 1000)
    for attempt in range(100):
        suffix = '' if attempt == 0 else '_%d' % attempt
        name = 'voice_%d%s.%s' % (stamp, suffix, ext)
        path = os.path.join(VOICE_UPLOAD_DIR, name)
        try:
            with open(path, 'xb') as f:
                f.write(data)
        except FileExistsError:
            continue
        except Exception:
            try:
                os.remove(path)
            except OSError:
                pass
            raise
        return path, name
    raise OSError('无法生成唯一的上传文件名')


def _prune_voice_uploads(keep_name=None):
    """上传目录只保留最近 VOICE_MAX_FILES 个文件，超出按 mtime 删最旧。

    keep_name 为刚保存的文件名（不删除）；任何清理失败都静默忽略，不影响任务。
    """
    try:
        files = []
        for name in os.listdir(VOICE_UPLOAD_DIR):
            path = os.path.join(VOICE_UPLOAD_DIR, name)
            if not os.path.isfile(path):
                continue
            try:
                files.append((os.path.getmtime(path), name, path))
            except OSError:
                continue
        files.sort(key=lambda item: (item[0], item[1]))
        excess = len(files) - max(1, int(VOICE_MAX_FILES))
        removed = 0
        for _mtime, name, path in files:
            if removed >= excess:
                break
            if keep_name and name == keep_name:
                continue
            try:
                os.remove(path)
                removed += 1
            except OSError:
                continue
    except Exception:                            # noqa: BLE001
        pass


def _publish_empty_repeated(pub, times=3, interval=0.05):
    """向 std_msgs/Empty 话题连发若干次，抗单次丢失（急停/复位）。"""
    times = max(1, int(times))
    for i in range(times):
        pub.publish(Empty())
        if i + 1 < times:
            time.sleep(interval)


def _terminate_process_group(proc, grace=1.0):
    """终止 voice.sh 整个进程组：SIGTERM → 短暂等待 → SIGKILL。

    voice.sh 由 Popen(..., start_new_session=True) 启动，pgid == proc.pid；
    这样 bash 拉起的 whisper / ros2 topic pub 等子进程也会一起被终止。
    """
    if proc is None:
        return
    pgid = proc.pid
    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        return
    except Exception:                            # noqa: BLE001
        try:
            proc.terminate()
        except Exception:                        # noqa: BLE001
            pass
    deadline = time.monotonic() + max(0.0, float(grace))
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            try:
                os.killpg(pgid, 0)
            except ProcessLookupError:
                return
            except Exception:                    # noqa: BLE001
                return
        time.sleep(0.02)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    except Exception:                            # noqa: BLE001
        try:
            proc.kill()
        except Exception:                        # noqa: BLE001
            pass


def _take_active_voice():
    """线程安全地取出当前 voice 进程句柄（并清空全局引用）。"""
    global _VOICE_PROC
    with SEARCH_LOCK:
        proc = _VOICE_PROC
        _VOICE_PROC = None
    return proc


def _terminate_active_voice(grace=1.0):
    """终止当前活动的 voice 进程组；没有则返回 False。"""
    proc = _take_active_voice()
    if proc is None:
        return False
    _terminate_process_group(proc, grace=grace)
    return True


def _mark_search_aborted(message='急停中止：已锁存急停并终止 voice.sh 识别'):
    """急停时把正在运行的 search_job 定格为 error，并返回 voice 进程句柄。

    必须先在 SEARCH_LOCK 内置好中止标记（_ABORTED_VOICE_JOBS），再杀进程；
    这样被杀线程随后结束时的 _finish_search_job 不会把状态写回 ok/error。
    """
    with SEARCH_LOCK:
        proc = _take_active_voice_locked()
        if SEARCH_JOB.get('state') == 'running' or SEARCH_JOB.get('running'):
            job_id = SEARCH_JOB.get('id')
            if job_id is not None:
                _ABORTED_VOICE_JOBS.add(job_id)
            SEARCH_JOB.update({
                'state': 'error',
                'running': False,
                'finished_at': time.time(),
                'exit_code': None,
                'message': message[:500],
                'stderr_tail': SEARCH_JOB.get('stderr_tail', ''),
            })
        return proc


def _take_active_voice_locked():
    """调用方必须已持有 SEARCH_LOCK：取出并清空 _VOICE_PROC。"""
    global _VOICE_PROC
    proc = _VOICE_PROC
    _VOICE_PROC = None
    return proc


def _start_voice_job(audio_path, source='box.wav', missing_label='box.wav'):
    """启动一次 voice.sh 后台识别任务（/api/search 与 /api/voice 共用）。

    - 急停锁存中：返回 409，不启动任何进程；
    - 同一时刻只允许一个 running：已有任务时返回 409（busy）；
    - 成功：立即返回 200，后台 daemon 线程执行 voice.sh <audio_path>，
      状态/识别文本/词表/错误从 /api/status.search_job 或 /api/search/status 读取；
    - /api/stop 与 SIGTERM 通过共享的 _VOICE_PROC / SEARCH_JOB 对两种来源同样生效。
    返回 (body, http_status)，调用方负责 jsonify。
    """
    with LOCK:
        estop = bool(STATE.get('estop', False))
    if estop:
        # C-07：急停锁存期间不启动 voice（需先 POST /api/reset 并等 estop=false）
        return {
            'ok': False,
            'error': '急停锁存中，需先复位',
            'estop': True,
        }, 409
    # High #2：options 有未确认请求时不得启动 voice（关闭 options→trigger 竞态）
    unconfirmed = _options_unconfirmed_response()
    if unconfirmed is not None:
        return unconfirmed
    if not os.path.exists(VOICE_SH):
        return {'ok': False, 'error': 'voice.sh 不存在'}, 500
    if not audio_path or not os.path.exists(audio_path):
        return {'ok': False, 'error': '%s 不存在' % missing_label}, 500
    with SEARCH_LOCK:
        busy = SEARCH_JOB['state'] == 'running' or SEARCH_JOB['running']
        if not busy:
            _ABORTED_VOICE_JOBS.clear()
            SEARCH_JOB.update({
                'id': SEARCH_JOB['id'] + 1,
                'state': 'running',
                'running': True,
                'started_at': time.time(),
                'finished_at': None,
                'exit_code': None,
                'message': '已开始后台语音识别（voice.sh，约 10–30 s）',
                'stdout_tail': '',
                'stderr_tail': '',
                'recognized_text': '',
                'query': '',
                'source': source,
            })
            job_id = SEARCH_JOB['id']
        snap = dict(SEARCH_JOB)
    if busy:
        return _busy_search_response(snap), 409
    try:
        threading.Thread(target=_run_search_job, args=(job_id, audio_path),
                         daemon=True).start()
    except Exception as exc:                     # noqa: BLE001
        _finish_search_job(job_id, 'error', None,
                           '无法启动后台任务线程：%s' % exc)
        return {'ok': False, 'error': '无法启动后台任务线程：%s' % exc}, 500
    return {
        'ok': True,
        'running': True,
        'message': '已开始后台语音识别（voice.sh，约 10–30 s）',
        'search_job': snap,
    }, 200


def _run_search_job(job_id, audio_path=None):
    """后台线程执行 voice.sh（whisper → /target_query + /search/trigger）。

    audio_path 为本次任务的音频文件（/api/search 用固定 box.wav，
    /api/voice 用服务端保存的上传文件）；缺省回退 WAV_FILE 兼容旧调用。
    """
    global _VOICE_PROC
    if audio_path is None:
        audio_path = WAV_FILE
    start_exc = None
    with SEARCH_LOCK:
        # 已急停/已切换任务/不在 running：不再启动 voice（避免急停后又拉起孤儿进程）
        if (SEARCH_JOB.get('id') != job_id
                or SEARCH_JOB.get('state') != 'running'
                or not SEARCH_JOB.get('running')
                or job_id in _ABORTED_VOICE_JOBS):
            return
        try:
            proc = subprocess.Popen(
                ['bash', VOICE_SH, audio_path],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                start_new_session=True,
            )
        except Exception as exc:                 # noqa: BLE001
            start_exc = exc
            proc = None
        else:
            _VOICE_PROC = proc
    if start_exc is not None:
        _finish_search_job(job_id, 'error', None,
                           '无法启动 voice.sh：%s' % start_exc)
        return

    out_text = ''
    err_text = ''
    exit_code = None
    try:
        timed_out = False
        try:
            out_b, err_b = proc.communicate(timeout=SEARCH_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            timed_out = True
            # 超时同样终止整个进程组（父 bash 死了，子进程也不能留）
            _terminate_process_group(proc, grace=0.5)
            try:
                out_b, err_b = proc.communicate(timeout=5)
            except Exception:                    # noqa: BLE001
                out_b, err_b = b'', b''
        exit_code = proc.returncode
        out_text = (out_b or b'').decode('utf-8', errors='replace')
        err_text = (err_b or b'').decode('utf-8', errors='replace')
        clean_out = _strip_ansi(out_text)
        clean_err = _strip_ansi(err_text)

        recognized = _extract_field(
            clean_out, r'识别结果\s*[:：]\s*([^\r\n]*)')
        if not recognized:
            recognized = _extract_field(
                clean_err, r'识别结果\s*[:：]\s*([^\r\n]*)')
        query = _extract_field(clean_out, r'目标词表\s*[:：]\s*([^\r\n]*)')
        if not query:
            query = _extract_field(clean_err, r'目标词表\s*[:：]\s*([^\r\n]*)')

        if timed_out:
            state = 'error'
            message = 'voice.sh 超时（%d s），已终止' % int(SEARCH_TIMEOUT_S)
        elif exit_code == 0:
            state = 'ok'
            if query:
                message = '语音识别完成，已注入词表并触发搜索'
            else:
                message = 'voice.sh 执行成功，但未从输出解析到目标词表'
        else:
            state = 'error'
            detail = _error_detail(clean_err, clean_out)
            if detail:
                message = 'voice.sh 失败（退出码 %s）：%s' % (
                    exit_code, detail)
            else:
                message = 'voice.sh 失败（退出码 %s）' % exit_code

        _finish_search_job(job_id, state, exit_code, message,
                           out_text, err_text, recognized, query)
    except Exception as exc:                     # noqa: BLE001
        _finish_search_job(job_id, 'error', exit_code,
                           '执行 voice.sh 时发生异常：%s' % exc,
                           out_text, err_text, '', '')
    finally:
        with SEARCH_LOCK:
            if _VOICE_PROC is proc:
                _VOICE_PROC = None


def _read_waypoints():
    pts = []
    if os.path.exists(WAYPOINTS_FILE):
        try:
            with open(WAYPOINTS_FILE) as f:
                for line in f:
                    p = line.split()
                    if len(p) >= 2:
                        try:
                            pts.append([float(p[0]), float(p[1])])
                        except ValueError:
                            pass
        except Exception:                        # noqa: BLE001
            pass
    return pts


class WebNode(Node):
    def __init__(self):
        # C-04：安全相关节点关闭 rclpy 参数服务（参数仍来自 launch/CLI）
        super().__init__('go2_web', start_parameter_services=False)
        self.create_subscription(String, '/search/mode', self._on_mode, 10)
        self.create_subscription(String, '/search/state', self._on_state, 10)
        # C-07：急停锁存状态（由 search_manager 发布）
        self.create_subscription(Bool, '/search/estop', self._on_estop, 10)
        self.create_subscription(Target, '/target/state', self._on_target, 10)
        self.create_subscription(Twist, '/cmd_vel_mux', self._on_vel, 10)
        # AMCL map 系位姿优先（收到后不再回退）；/utlidar/robot_pose（uslam）
        # 仅在从未收到 AMCL 时作为初始化回退
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 self._on_amcl_pose, 10)
        self.create_subscription(PoseStamped, '/utlidar/robot_pose',
                                 self._on_lidar_pose, 10)
        self.create_subscription(String, '/search/progress',
                                 self._on_progress, 10)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(String, '/target_query', self._on_query, 10)
        # 执行端只读状态心跳（Jetson bridge/servo 约 1 Hz 发布；String JSON）
        self.create_subscription(
            String, BRIDGE_STATUS_TOPIC, self._on_bridge_status, 10)
        self.create_subscription(
            String, SERVO_STATUS_TOPIC, self._on_servo_status, 10)
        self.mode_pub = self.create_publisher(String, '/search/mode', 10)
        self.abort_pub = self.create_publisher(Empty, '/search/abort', 10)
        self.reset_pub = self.create_publisher(Empty, '/search/reset', 10)
        self.waypoint_cmd_pub = self.create_publisher(
            String, '/waypoints_cmd', 10)
        self.query_pub = self.create_publisher(String, '/target_query', 10)
        # 搜索方式选项（String JSON）：只在下一次任务生效，由 search_manager 校验
        self.options_pub = self.create_publisher(
            String, '/search/options', 10)

    def _on_mode(self, msg):
        with LOCK:
            STATE['mode'] = msg.data

    def _on_state(self, msg):
        with LOCK:
            STATE['state'] = msg.data
            STATE['search_manager_at'] = time.monotonic()   # search_manager 心跳

    def _on_estop(self, msg):
        """急停锁存状态（/search/estop，Bool）→ STATE['estop']。"""
        with LOCK:
            STATE['estop'] = bool(msg.data)
            STATE['search_manager_at'] = time.monotonic()   # search_manager 心跳

    def _on_target(self, msg):
        with LOCK:
            STATE['target'] = {
                'valid': bool(msg.valid),
                'label': msg.label,
                'score': float(msg.score),
                'distance_m': float(msg.distance_m),
                'dx_px': float(msg.dx_px),
            }
            STATE['detector_at'] = time.monotonic()   # detector 心跳（10Hz）

    def _on_vel(self, msg):
        with LOCK:
            STATE['cmd_vel'] = {
                'vx': float(msg.linear.x),
                'vy': float(msg.linear.y),
                'wz': float(msg.angular.z),
            }
            STATE['mux_at'] = time.monotonic()        # cmd_vel_mux 心跳（20Hz）

    def _on_amcl_pose(self, msg):
        """AMCL 位姿（map 系）：始终优先更新 STATE['pose']。"""
        global _AMCL_POSE_AT
        fields = _pose_fields(msg.pose.pose)
        with LOCK:
            STATE['pose'] = fields
            STATE['pose_source'] = 'amcl'
            _AMCL_POSE_AT = time.monotonic()

    def _on_lidar_pose(self, msg):
        """/utlidar/robot_pose（uslam 系）初始化回退。

        只在从未收到过 /amcl_pose 时更新 STATE['pose']（pose_source='lidar'）；
        一旦收到过 AMCL（map 系），即使 AMCL 之后长时间不再发布，也保留 AMCL
        的最后已知位姿，绝不被 lidar 覆盖（两者可能差 1–2 m，且与 search_manager
        实际用于规划的 AMCL 位姿保持一致）。
        """
        with LOCK:
            if _AMCL_POSE_AT is not None:
                return
            STATE['pose'] = _pose_fields(msg.pose)
            STATE['pose_source'] = 'lidar'

    # 兼容旧名：外部（临时测试/脚本）可能直接调用 _on_pose 模拟 robot_pose
    def _on_pose(self, msg):
        self._on_lidar_pose(msg)

    def _on_progress(self, msg):
        """search_manager 任务进度（String JSON）；解析失败保存 {}。"""
        raw = getattr(msg, 'data', None)
        data = {}
        if isinstance(raw, dict):
            data = dict(raw)
        else:
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    data = parsed
            except (TypeError, ValueError):
                data = {}
        with LOCK:
            STATE['progress'] = data
            # 收到即说明 search_manager 仍在发心跳（即使 JSON 无效）
            STATE['search_manager_at'] = time.monotonic()

    def _on_plan(self, msg):
        pts = [[float(p.pose.position.x), float(p.pose.position.y)]
               for p in msg.poses]
        with LOCK:
            STATE['plan'] = pts

    def _on_query(self, msg):
        """当前检测词表：/target_query（空串=清除）。"""
        text = str(msg.data or '').strip()
        with LOCK:
            STATE['query'] = text

    def _on_bridge_status(self, msg):
        """Jetson bridge 状态心跳（String JSON，约 1Hz）→ 只读缓存。

        JSON 解析失败也记录时间戳与 error，供 /api/status.services 显示
        offline/invalid（不抛异常、不 500）。
        """
        _store_actuator_status('bridge_status', getattr(msg, 'data', None))

    def _on_servo_status(self, msg):
        """Jetson servo 状态心跳（String JSON，约 1Hz）→ 只读缓存。"""
        _store_actuator_status('servo_status', getattr(msg, 'data', None))


def _map_info():
    try:
        import yaml
        if not os.path.exists(MAP_YAML):
            return None
        with open(MAP_YAML) as f:
            d = yaml.safe_load(f)
        origin = d.get('origin', [0.0, 0.0, 0.0])
        return {
            'resolution': float(d.get('resolution', 0.05)),
            'origin': [float(origin[0]), float(origin[1])],
        }
    except Exception:                            # noqa: BLE001
        return None


def _ensure_map_png():
    try:
        import cv2
        if not os.path.exists(MAP_PGM):
            return False
        src_m = os.path.getmtime(MAP_PGM)
        if os.path.exists(MAP_PNG) and os.path.getmtime(MAP_PNG) >= src_m:
            return True
        img = cv2.imread(MAP_PGM, cv2.IMREAD_GRAYSCALE)
        if img is None:
            return False
        cv2.imwrite(MAP_PNG_ATOM, img)
        os.replace(MAP_PNG_ATOM, MAP_PNG)
        return True
    except Exception:                            # noqa: BLE001
        return False


app = Flask(__name__, static_folder=ROOT, static_url_path='')
# 整个请求体的硬上限（音频上限 + multipart 余量），防超大请求拖垮后端；
# /api/voice 内还会按音频文件本身大小再校验一次（精确到 10 MB）。
app.config['MAX_CONTENT_LENGTH'] = VOICE_MAX_BYTES + VOICE_BODY_SLACK
NODE = None


@app.errorhandler(413)
def _request_too_large(err):                     # noqa: ARG001
    """请求体超过 MAX_CONTENT_LENGTH 时返回 JSON 413（而不是 Flask 默认 HTML 页）。"""
    return jsonify({
        'ok': False,
        'error': '请求体过大（音频文件上限 %s）' % _voice_limit_text(),
    }), 413


@app.route('/')
def index():
    return send_file(os.path.join(ROOT, 'index.html'))


@app.route('/api/logs')
def api_logs():
    """各服务日志尾部（前端「日志」面板用）。

    ?source=search|mux|detector|nav2|web  只看某一服务（默认全部）
    ?lines=40                             每个服务返回的行数（1~200）
    """
    try:
        n = int(request.args.get('lines', '40'))
    except ValueError:
        n = 40
    n = max(1, min(n, 200))
    source = str(request.args.get('source', '')).strip().lower()
    out = []
    for name, path in LOG_FILES:
        if source and source != name:
            continue
        lines = []
        try:
            if os.path.exists(path):
                with open(path, 'rb') as f:
                    f.seek(0, os.SEEK_END)
                    size = f.tell()
                    f.seek(max(0, size - 65536))
                    data = f.read().decode('utf-8', errors='replace')
                lines = [ln for ln in data.splitlines() if ln.strip()][-n:]
        except Exception:                        # noqa: BLE001
            lines = []
        out.append({'name': name, 'path': path, 'lines': lines})
    return jsonify({'ok': True, 'logs': out})


@app.route('/api/status')
def api_status():
    with LOCK:
        progress = (dict(STATE['progress'])
                    if isinstance(STATE.get('progress'), dict) else {})
        st = {
            'mode': STATE['mode'],
            'state': STATE['state'],
            'target': dict(STATE['target']),
            'cmd_vel': dict(STATE['cmd_vel']),
            'pose': dict(STATE['pose']),
            'pose_source': STATE.get('pose_source', 'none'),
            'progress': progress,
            'plan': [list(p) for p in STATE['plan']],
            'query': STATE['query'],
            'estop': bool(STATE.get('estop', False)),
        }
    # 搜索方式：只以 /search/progress 生效字段为准（缺失为 null/confirmed=false），
    # 附带是否有未确认请求（pending），绝不回退到请求值
    st['search_options'] = _search_options_status(progress)
    st['waypoints'] = _read_waypoints()
    st['search_job'] = _search_job_snapshot()
    # 服务状态聚合（WSL 服务 / Jetson bridge+servo / 1314 推流与相机；只读）
    # 不订阅/发布新命令、不执行 shell；/proc 与 HTTP 探测有短超时和缓存；
    # 心跳缺失/超时/坏 JSON 均降级为 offline+error，不让 /api/status 500。
    try:
        st['services'] = _services_snapshot()
    except Exception as exc:                     # noqa: BLE001
        st['services'] = {
            'ready': False,
            'actuators_ready': False,
            'all_ready': False,
            'blockers': [{
                'service': 'web',
                'code': 'services_snapshot_failed',
                'message': '服务状态聚合异常：%s' % exc,
            }],
            'hints': [],
            'error': str(exc),
        }
    return jsonify(st)


@app.route('/api/map')
def api_map():
    info = _map_info()
    if info is None:
        return jsonify({'error': 'map yaml not found'}), 404
    try:
        import cv2
        img = cv2.imread(MAP_PGM, cv2.IMREAD_GRAYSCALE)
        if img is None:
            return jsonify({'error': 'map pgm not found'}), 404
        h, w = img.shape[:2]
    except Exception:                            # noqa: BLE001
        return jsonify({'error': 'cannot read map'}), 500
    info.update({'width': int(w), 'height': int(h), 'image': '/map.png'})
    return jsonify(info)


@app.route('/map.png')
def map_png():
    if not _ensure_map_png():
        return 'map not found', 404
    return send_file(MAP_PNG, mimetype='image/png')


@app.route('/api/options', methods=['POST'])
def api_options():
    """设置搜索方式；等待 search_manager 通过 progress 回显确认后才算成功。

    请求 JSON：{"mode": "waypoint"|"in_view", "scan_in_place": true|false}；
    可只给其中一个字段（省略字段沿用当前生效值），两者都不给或取值非法 → 400。
    搜索任务进行中（search_manager 非 IDLE / progress 非 IDLE / voice 识别任务
    running）→ 409，不发布。急停锁存中允许设置（只影响下一次任务，不触发、不改锁存）。
    成功路径：分配服务端单调递增 rev（>= 已知 progress.options_rev），发布
    /search/options（完整 JSON + rev），轮询等待 /search/progress.options_rev == rev
    （最多 OPTIONS_CONFIRM_TIMEOUT_S ≈ 1.5s）：
      - 确认 → 200 {"ok": true, "confirmed": true, "options": {...}, "revision": rev}
      - 超时 → 504 {"ok": false, "confirmed": false,
                    "error": "搜索管理器未确认（服务未运行或任务进行中），选项未生效",
                    "revision": rev}
        且不更新任何「当前生效」状态；未确认请求会令 /api/search 与 /api/voice
        返回 409（直到 progress 回显该 rev 或更新的 options 请求被确认）。
    生效值只以 /search/progress 的 search_mode / scan_in_place / options_rev 为准。
    """
    global NODE, _OPTIONS_REV, _OPTIONS_PENDING
    data = request.get_json(silent=True)
    progress = _progress_snapshot()
    current = _progress_search_options(progress)
    fallback = {
        'mode': (current['mode'] if current['mode'] is not None
                 else DEFAULT_SEARCH_OPTIONS['mode']),
        'scan_in_place': (current['scan_in_place']
                          if isinstance(current['scan_in_place'], bool)
                          else DEFAULT_SEARCH_OPTIONS['scan_in_place']),
    }
    opts, error = _parse_search_options_payload(data, fallback)
    if error:
        return jsonify({'ok': False, 'error': error}), 400
    if _search_options_busy():
        return jsonify({
            'ok': False,
            'error': '任务进行中，不能修改搜索方式',
            'busy': True,
        }), 409
    if NODE is None:
        return jsonify({'ok': False, 'error': 'NODE 未就绪'}), 500
    with OPTIONS_LOCK:
        with LOCK:
            known = _progress_search_options(STATE.get('progress'))['revision']
        base = max(int(_OPTIONS_REV),
                   int(known) if known is not None else 0)
        _OPTIONS_REV = base + 1
        rev = _OPTIONS_REV
        _OPTIONS_PENDING = {'rev': rev, 'options': dict(opts)}
    payload = dict(opts)
    payload['rev'] = rev
    msg = String()
    msg.data = json.dumps(payload, ensure_ascii=False, separators=(',', ':'))
    try:
        NODE.options_pub.publish(msg)
    except Exception as exc:                     # noqa: BLE001
        with OPTIONS_LOCK:
            if _OPTIONS_PENDING and _OPTIONS_PENDING.get('rev') == rev:
                _OPTIONS_PENDING = None
        return jsonify({'ok': False, 'error': str(exc)}), 500

    deadline = time.monotonic() + max(0.0, float(OPTIONS_CONFIRM_TIMEOUT_S))
    poll = max(0.001, float(OPTIONS_POLL_S))
    confirmed = False
    while True:
        cur_rev = _progress_search_options(_progress_snapshot())['revision']
        if cur_rev == rev:
            confirmed = True
            break
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        time.sleep(min(poll, remaining))
    if confirmed:
        with OPTIONS_LOCK:
            if _OPTIONS_PENDING and _OPTIONS_PENDING.get('rev') == rev:
                _OPTIONS_PENDING = None
        return jsonify({
            'ok': True,
            'confirmed': True,
            'options': dict(opts),
            'revision': rev,
        })
    # 超时：保持 pending（未确认请求），不更新生效值；/api/search|voice 会 409
    return jsonify({
        'ok': False,
        'confirmed': False,
        'error': '搜索管理器未确认（服务未运行或任务进行中），选项未生效',
        'revision': rev,
    }), 504


@app.route('/api/search', methods=['POST'])
def api_search():
    """触发搜索：后台线程执行 voice.sh（固定 box.wav），立即返回；结果看 search_job。"""
    body, status = _start_voice_job(WAV_FILE, source='box.wav',
                                    missing_label='box.wav')
    return jsonify(body), status


@app.route('/api/voice', methods=['POST'])
def api_voice():
    """网页语音输入：上传音频 → 后台执行 voice.sh（识别 → 注入词表并触发搜索）。

    请求（二选一）：
    - multipart/form-data，字段名 file（推荐；文件名需带 wav/webm/ogg/mp3/m4a 扩展名）；
    - audio/* 原始请求体（扩展名由 Content-Type 推断，如 audio/webm）。
    校验：非空、单文件 ≤ VOICE_MAX_BYTES（默认 10 MB，超限 413）、
    扩展名/Content-Type 白名单（400）。文件名只由服务端生成
    voice_<epoch_ms>.<ext>，保存到 ~/go2/voice_uploads/，绝不使用客户端文件名路径。

    解码：不依赖系统 ffmpeg —— voice.sh 内的 faster-whisper 通过 PyAV（av）解码，
    已实测 wav / webm(opus) / ogg(opus) / mp3 / m4a(AAC) 均可直接识别。
    任务复用 search_job / SEARCH_LOCK / 进程组终止 / 超时 / 急停逻辑：
    source='web_voice'；running/急停时返回 409（/api/search 仍跑 box.wav）。
    """
    with LOCK:
        estop = bool(STATE.get('estop', False))
    if estop:
        return jsonify({
            'ok': False,
            'error': '急停锁存中，需先复位',
            'estop': True,
        }), 409
    # High #2：options 有未确认请求时直接拒绝，不解析/不落盘上传文件
    unconfirmed = _options_unconfirmed_response()
    if unconfirmed is not None:
        body, status = unconfirmed
        return jsonify(body), status
    if not os.path.exists(VOICE_SH):
        return jsonify({'ok': False, 'error': 'voice.sh 不存在'}), 500
    # 先按 Content-Length 粗筛，避免超大 multipart 先落盘/入内存
    try:
        content_length = request.content_length
    except Exception:                            # noqa: BLE001
        content_length = None
    if (content_length is not None
            and content_length > VOICE_MAX_BYTES + VOICE_BODY_SLACK):
        return jsonify({
            'ok': False,
            'error': '音频文件过大（上限 %s）' % _voice_limit_text(),
        }), 413
    with SEARCH_LOCK:
        busy = SEARCH_JOB['state'] == 'running' or SEARCH_JOB['running']
        if busy:
            snap = dict(SEARCH_JOB)
    if busy:
        return jsonify(_busy_search_response(snap)), 409

    if request.mimetype == 'multipart/form-data':
        upload = request.files.get('file')
        if upload is None:
            return jsonify({
                'ok': False,
                'error': '缺少音频文件（multipart 字段名 file）',
            }), 400
        filename = upload.filename or ''
        ctype = upload.mimetype or upload.content_type or ''
        ext, err = _voice_ext(filename, ctype)
        if err:
            return jsonify({'ok': False, 'error': err}), 400
        try:
            # 多读 1 字节用于判断是否超限；后端只按大小限制（不做时长探测）
            data = upload.read(VOICE_MAX_BYTES + 1)
        finally:
            try:
                upload.close()
            except Exception:                    # noqa: BLE001
                pass
    else:
        ctype = request.mimetype or ''
        if not ctype.startswith('audio/'):
            return jsonify({
                'ok': False,
                'error': '请用 multipart/form-data（字段名 file）或 audio/* 原始请求体上传音频',
            }), 400
        ext, err = _voice_ext('', ctype)
        if err:
            return jsonify({'ok': False, 'error': err}), 400
        # 已由 MAX_CONTENT_LENGTH 兜底；Flask 对超限请求会抛 413 → _request_too_large
        data = request.get_data(cache=False)
    if not data:
        return jsonify({'ok': False, 'error': '音频文件为空'}), 400
    if len(data) > VOICE_MAX_BYTES:
        return jsonify({
            'ok': False,
            'error': '音频文件过大（上限 %s）' % _voice_limit_text(),
        }), 413
    try:
        audio_path, audio_name = _save_voice_upload(data, ext)
    except Exception as exc:                     # noqa: BLE001
        return jsonify({
            'ok': False,
            'error': '保存上传音频失败：%s' % exc,
        }), 500
    _prune_voice_uploads(keep_name=audio_name)
    body, status = _start_voice_job(audio_path, source='web_voice',
                                    missing_label='上传的音频')
    if status != 200:
        # 竞态（刚好有别的任务启动）或急停：清理刚保存、未被任务使用的文件
        try:
            if os.path.exists(audio_path):
                os.remove(audio_path)
        except Exception:                        # noqa: BLE001
            pass
    return jsonify(body), status


@app.route('/api/search/status', methods=['GET'])
def api_search_status():
    """最近一次搜索任务状态（search_job + search_manager 任务进度 progress）。"""
    return jsonify({
        'ok': True,
        'search_job': _search_job_snapshot(),
        'progress': _progress_snapshot(),
    })


@app.route('/api/stop', methods=['POST'])
def api_stop():
    """急停：① 锁存（连发 /search/abort）② 杀 voice 进程组 ③ job=error ④ mode=stop。

    锁存会一直保持，直到操作者显式 POST /api/reset（/search/reset）。
    只发 /search/mode=stop 不够 —— search_manager 的授权心跳会在 0.2s 内
    把档位发回去。
    """
    global NODE
    err = None
    # ① 先锁存：连发 3 次 /search/abort（search_manager 置锁存，mux 强制 stop）
    try:
        if NODE is not None:
            _publish_empty_repeated(NODE.abort_pub, times=3, interval=0.05)
    except Exception as exc:                     # noqa: BLE001
        err = exc
    # ② 立即取走 voice 进程句柄并标中止（线程回调不再覆盖），③ 定格 job=error，
    # 再杀整个进程组；即使 voice 已退出/还没启动也不会留下孤儿继续发触发。
    try:
        proc = _mark_search_aborted()
        _terminate_process_group(proc, grace=1.0)
    except Exception as exc:                     # noqa: BLE001
        if err is None:
            err = exc
    # ④ 再把 mux 切 stop
    try:
        if NODE is not None:
            msg = String()
            msg.data = 'stop'
            NODE.mode_pub.publish(msg)
    except Exception as exc:                     # noqa: BLE001
        if err is None:
            err = exc
    if err is not None:
        return jsonify({'ok': False, 'error': str(err)}), 500
    return jsonify({'ok': True})


@app.route('/api/reset', methods=['POST'])
def api_reset():
    """急停复位：连发 /search/reset（Empty）清除锁存；不触发搜索，幂等。"""
    global NODE
    try:
        if NODE is not None:
            _publish_empty_repeated(NODE.reset_pub, times=3, interval=0.05)
        return jsonify({
            'ok': True,
            'message': '已发送急停复位（/search/reset），等待 /search/estop=false',
        })
    except Exception as exc:                     # noqa: BLE001
        return jsonify({'ok': False, 'error': str(exc)}), 500


@app.route('/api/waypoints', methods=['POST'])
def api_add_waypoint():
    """添加航点 {x, y}。"""
    global NODE
    if NODE is None:
        return jsonify({'ok': False, 'error': 'NODE 未就绪'}), 500
    data = request.get_json(silent=True) or {}
    try:
        x = float(data['x'])
        y = float(data['y'])
    except (KeyError, TypeError, ValueError):
        return jsonify({'ok': False, 'error': '需要 x 和 y（数字）'}), 400
    msg = String()
    msg.data = 'add %.3f %.3f' % (x, y)
    NODE.waypoint_cmd_pub.publish(msg)
    return jsonify({'ok': True, 'message': 'add %.2f %.2f' % (x, y)})


@app.route('/api/waypoints', methods=['DELETE'])
def api_clear_waypoints():
    """清空所有航点。"""
    global NODE
    if NODE is None:
        return jsonify({'ok': False, 'error': 'NODE 未就绪'}), 500
    msg = String()
    msg.data = 'clear'
    NODE.waypoint_cmd_pub.publish(msg)
    return jsonify({'ok': True})


@app.route('/api/waypoints/<int:idx>', methods=['DELETE'])
def api_delete_waypoint(idx):
    """删除指定航点（0-based 索引）。"""
    global NODE
    if NODE is None:
        return jsonify({'ok': False, 'error': 'NODE 未就绪'}), 500
    msg = String()
    msg.data = 'delete %d' % idx
    NODE.waypoint_cmd_pub.publish(msg)
    return jsonify({'ok': True, 'message': 'delete %d' % idx})


@app.route('/api/query', methods=['POST'])
def api_query():
    """注入/清除检测词表。

    text 为空 = 清除词表（detector 停止检测）。
    """
    global NODE
    if NODE is None:
        return jsonify({'ok': False, 'error': 'NODE 未就绪'}), 500
    data = request.get_json(silent=True) or {}
    text = str(data.get('text', '')).strip()
    msg = String()
    msg.data = text
    NODE.query_pub.publish(msg)
    return jsonify({'ok': True, 'text': text})


def _on_sigterm(signum, frame):
    """rclpy.init() 会接管 SIGTERM，主线程被 app.run 占着时退不掉 —— 这里强制退出。

    退出前先终止活动的 voice.sh 整个进程组，避免孤儿继续 /target_query + /search/trigger。
    """
    try:
        _terminate_active_voice()
    except Exception:                            # noqa: BLE001
        pass
    finally:
        os._exit(0)


def main():
    global NODE
    port = int(os.environ.get('GO2_WEB_PORT', '8000'))
    rclpy.init()
    signal.signal(signal.SIGTERM, _on_sigterm)   # 必须在 rclpy.init 之后
    NODE = WebNode()
    threading.Thread(target=rclpy.spin, args=(NODE,), daemon=True).start()
    with LOCK:
        STATE['waypoints'] = _read_waypoints()
    app.run(host='0.0.0.0', port=port, debug=False, use_reloader=False,
            threaded=True)


if __name__ == '__main__':
    main()
