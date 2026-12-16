"""Debug-only MJPEG 推流节点（Flask，默认 1314 端口）。

用途：手动跑起来、浏览器看画面，**只为调相机角度/高度/光照**，不是常驻服务。

- 订阅 `/d435i/color/image_raw`（BEST_EFFORT + depth 1，只取最新帧）
- 可选叠加 YOLO-World 检测框（CPU 上一帧约 2.3 s，所以是"上一次推理的结果"叠在最新画面上）
- 画面恒定叠加：中心十字、三分线、分辨率、FPS、推理耗时、框数、帧龄

端点：
    /           HTML 页面（内嵌 MJPEG，默认走 /video）
    /video      MJPEG 流（调试页 / 手动调试用）
    /stream     MJPEG 流（与 /video 完全同一个生成器，网页前端 web/index.html 用这个）
    /snapshot   单帧 JPEG（用来存图判断角度）
    /status     JSON 状态

⚠️ `/video` 与 `/stream` 共用同一个 `_mjpeg()`，任何一端改动都会同时影响两者；
   前端（scripts/web/index.html）和 API.md 写的是 `/stream`，不要只保留其中一个。

⚠️ CLIP 权重按 **CWD 相对路径** 查找（`./weights/clip/ViT-B-32.pt`），
   所以必须在 `/ws/test` 下启动，否则会尝试联网下载。
"""

import logging
import threading
import time

import cv2
import numpy as np
import rclpy
from flask import Flask, Response, jsonify
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

try:
    from go2_interfaces.msg import Target
except Exception:                                # 没装 go2_interfaces 也能跑
    Target = None

# 推理线程和推流线程都在抢 GIL；cv2 自己再开线程只会让争抢更严重
cv2.setNumThreads(1)

try:
    from ultralytics import YOLOWorld
except Exception:                                # 推理只是可选项
    YOLOWorld = None


def load_ultralytics():
    """延迟导入：只在真的要用推理时才付 torch 的加载代价。

    在 Jetson 上 `import ultralytics` 会连带加载 torch/torchvision，
    CPU 上要十几秒；纯看画面调角度时不该等这个。
    """
    try:
        from ultralytics import YOLOWorld as _YOLOWorld
        return _YOLOWorld
    except Exception as exc:
        logging.warning('ultralytics unavailable: %s' % exc)
        return None


def as_bool(value):
    """launch 传进来的布尔参数可能是字符串。

    ⚠️ 别用 bool(value)：bool('false') 是 True。
    """
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on', 'y')


PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>Go2 调试推流</title>
<style>
 body{margin:0;background:#141414;color:#ddd;
      font:14px/1.6 "Microsoft YaHei",system-ui,sans-serif}
 header{padding:10px 14px;background:#1f1f1f;border-bottom:1px solid #333;
        display:flex;gap:9px;align-items:center}
 .dot{width:9px;height:9px;border-radius:50%;background:#c0392b;flex:0 0 auto}
 .dot.ok{background:#2ecc71}
 #wrap{display:flex;justify-content:center;padding:10px}
 img{max-width:100%;border:1px solid #333}
 #st{display:flex;flex-wrap:wrap;gap:8px;padding:2px 12px 10px}
 .k{background:#1f1f1f;border:1px solid #2e2e2e;border-radius:6px;
    padding:7px 12px;min-width:108px}
 .k i{display:block;color:#7d8a99;font-style:normal;font-size:12px}
 .k s{display:block;color:#eaeaea;font-size:17px;text-decoration:none}
 #hint{padding:0 12px 16px;color:#7d8a99;font-size:12.5px}
</style></head><body>
<header><span class="dot" id="dot"></span><span id="state">正在连接后台…</span></header>
<div id="wrap"><img id="v" src="/video"></div>
<div id="st">
 <div class="k"><i>分辨率</i><s id="k-res">—</s></div>
 <div class="k"><i>接收帧率</i><s id="k-fps">—</s></div>
 <div class="k"><i>推理耗时</i><s id="k-inf">—</s></div>
 <div class="k"><i>检出框数</i><s id="k-box">—</s></div>
 <div class="k"><i>画面延迟</i><s id="k-age">—</s></div>
 <div class="k"><i>累计帧数</i><s id="k-seq">—</s></div>
</div>
<div id="hint"></div>
<script>
function put(id, text){ document.getElementById(id).textContent = text; }
async function tick(){
  try{
    const r = await fetch('/status', {cache:'no-store'});
    const s = await r.json();
    document.getElementById('dot').className = 'dot ok';
    put('state', '连接正常 · 端口 ' + location.port);
    put('k-res', s.w + ' × ' + s.h);
    put('k-fps', s.fps.toFixed(1) + ' 帧/秒');
    put('k-inf', s.infer_ms.toFixed(0) + ' 毫秒');
    put('k-box', s.boxes + ' 个');
    put('k-age', s.age_ms.toFixed(0) + ' 毫秒');
    put('k-seq', s.frames + ' 帧');
    put('hint', s.warn ? ('⚠ ' + s.warn) : '');
  }catch(e){
    document.getElementById('dot').className = 'dot';
    put('state', '连不上后台 · 服务未启动，或被代理拦截');
    put('hint', '若服务确实在跑，请把 192.168.123.* 加入代理例外');
  }
}
setInterval(tick, 500); tick();
</script></body></html>"""

# 低于这个置信度的框画成灰色（对应阶段 1 在真实数据上标定的可用阈值）
CONF_MIN = 0.35


class DebugStream(Node):
    def __init__(self):
        super().__init__('debug_stream')

        self.topic = str(self.declare_parameter('topic', '/d435i/color/image_raw').value)
        self.target_topic = str(self.declare_parameter('target_topic', '/target/state').value)
        self.draw_target = as_bool(self.declare_parameter('draw_target', True).value)
        self.target_timeout = float(self.declare_parameter('target_timeout', 1.5).value)
        self.port = int(self.declare_parameter('port', 1314).value)
        self.host = str(self.declare_parameter('host', '0.0.0.0').value)
        self.stream_fps = float(self.declare_parameter('stream_fps', 15.0).value)
        self.jpeg_quality = int(self.declare_parameter('jpeg_quality', 75).value)
        self.overlay = as_bool(self.declare_parameter('overlay', True).value)
        self.enable_inference = as_bool(
            self.declare_parameter('enable_inference', False).value)
        self.weights = str(self.declare_parameter('weights', 'yolov8s-worldv2.pt').value)
        self.conf = float(self.declare_parameter('conf', 0.2).value)
        self.imgsz = int(self.declare_parameter('imgsz', 416).value)
        self.infer_period = float(self.declare_parameter('infer_period', 3.0).value)
        self.classes = [c.strip() for c in
                        str(self.declare_parameter(
                            'classes', 'black cup,white cup').value).split(',')
                        if c.strip()]

        self._lock = threading.Lock()
        self._raw = None
        self._raw_stamp_ns = 0
        self._raw_seq = 0
        self._infer_seq = -1
        self._dets = []          # [(x1,y1,x2,y2,label,score)]，推理输出只存框
        self._dets_t = 0.0       # 上一次推理完成的时间（monotonic）
        self._target = None      # 最近一条 go2_interfaces/Target
        self._target_t = 0.0
        self._jpeg = None
        self._recv_n = 0
        self._stop = threading.Event()
        self._stats = {'w': 0, 'h': 0, 'fps': 0.0, 'infer_ms': 0.0,
                       'boxes': 0, 'age_ms': 0.0, 'det_age_ms': -1.0,
                       'frames': 0, 'warn': ''}

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.history = HistoryPolicy.KEEP_LAST
        self.create_subscription(Image, self.topic, self._on_image, qos)

        if self.draw_target:
            if Target is None:
                self.get_logger().warning('go2_interfaces 不可用，无法画检测框')
            else:
                self.create_subscription(Target, self.target_topic,
                                         self._on_target, 10)

        self._model = None
        if self.enable_inference:
            model_cls = load_ultralytics()
            if model_cls is None:
                self._stats['warn'] = 'ultralytics not importable'
                self.get_logger().warning('ultralytics 不可用，只推原始画面')
            else:
                self.get_logger().info('loading %s with classes %s'
                                       % (self.weights, self.classes))
                # 单线程 torch：多线程会让 GIL 争抢变严重，反而把 rclpy 饿死
                try:
                    import torch
                    torch.set_num_threads(1)
                    self.get_logger().info('torch.set_num_threads(1)')
                except Exception as exc:
                    self.get_logger().warning('torch.set_num_threads failed: %s' % exc)
                self._model = model_cls(self.weights)
                self._model.set_classes(self.classes)
                threading.Thread(target=self._infer_loop,
                                 name='infer', daemon=True).start()

        threading.Thread(target=self._encode_loop, name='encode', daemon=True).start()

        self._app = self._build_app()
        threading.Thread(target=self._serve, name='flask', daemon=True).start()

        self.get_logger().info(
            'debug stream ready -> http://%s:%d   topic=%s   inference=%s'
            % (self.host, self.port, self.topic, self._model is not None))
        self.get_logger().info(
            'routes: / (HTML)  /video (MJPEG)  /stream (MJPEG, alias of /video)  '
            '/snapshot (JPEG)  /status (JSON)')

    # ---------------------------------------------------------------- ros side
    def _on_image(self, msg):
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            msg.height, msg.width, 3)
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self._lock:
            self._raw = img.copy()
            self._raw_stamp_ns = stamp_ns
            self._raw_seq += 1
            self._recv_n += 1
            self._stats['w'] = msg.width
            self._stats['h'] = msg.height
            self._stats['frames'] = self._recv_n

    # ------------------------------------------------------------ target 订阅
    def _on_target(self, msg):
        """记录检测节点（跑在 5060 上）算出来的目标，由推流线程画到最新帧。"""
        with self._lock:
            self._target = msg
            self._target_t = time.monotonic()

    # ------------------------------------------------------------- infer thread
    def _infer_loop(self):
        """只生产「框」，不生产图像。

        ⚠️ 早期版本这里存了 `res.plot()` 的整张图，然后推流线程直接复用它，
        结果画面永远停在第一帧。正确做法是把框画在推流时的最新帧上。
        """
        while not self._stop.is_set() and rclpy.ok():
            with self._lock:
                img = self._raw
                seq = self._raw_seq
            if img is None or seq == self._infer_seq:
                time.sleep(0.05)
                continue

            t0 = time.perf_counter()
            try:
                kw = {'conf': self.conf, 'verbose': False}
                if self.imgsz > 0:
                    kw['imgsz'] = self.imgsz
                res = self._model(img, **kw)[0]
                dets = []
                for b, c, s in zip(res.boxes.xyxy, res.boxes.cls, res.boxes.conf):
                    x1, y1, x2, y2 = [float(v) for v in b.tolist()]
                    dets.append((x1, y1, x2, y2,
                                 str(res.names[int(c)]), float(s)))
            except Exception as exc:
                self.get_logger().error('inference failed: %s' % exc)
                time.sleep(1.0)
                continue
            ms = (time.perf_counter() - t0) * 1000.0

            with self._lock:
                self._dets = dets
                self._dets_t = time.monotonic()
                self._infer_seq = seq
                self._stats['infer_ms'] = ms
                self._stats['boxes'] = len(dets)

            # 让出时间给 rclpy 执行器和推流线程，否则新帧进不来、画面冻住
            rest = self.infer_period - ms / 1000.0
            if rest > 0:
                time.sleep(rest)

    # ------------------------------------------------------------ encode thread
    def _encode_loop(self):
        period = 1.0 / max(self.stream_fps, 1.0)
        last_n = 0
        last_t = time.monotonic()

        while not self._stop.is_set():
            with self._lock:
                img = self._raw                     # 永远是「最新帧」
                dets = list(self._dets)             # 框可能是上一次推理的
                dets_t = self._dets_t
                target_t = self._target_t
                recv_n = self._recv_n
                age_ms = ((self.get_clock().now().nanoseconds - self._raw_stamp_ns)
                          / 1e6) if self._raw_stamp_ns else 0.0
                self._stats['age_ms'] = age_ms
                # ⚠️ 这里必须是 target_t（/target/state 的到达时间），
                #    不是 dets_t（本地推理时间）。之前写错，
                #    inference=False 时永远显示 -1，误导排查方向。
                if target_t:
                    self._stats['det_age_ms'] = (time.monotonic() - target_t) * 1000.0
                elif dets_t:
                    self._stats['det_age_ms'] = (time.monotonic() - dets_t) * 1000.0
                else:
                    self._stats['det_age_ms'] = -1.0

            now = time.monotonic()
            if now - last_t >= 1.0:
                with self._lock:
                    self._stats['fps'] = (recv_n - last_n) / (now - last_t)
                last_n = recv_n
                last_t = now

            if img is None:
                time.sleep(0.05)
                continue

            out = img.copy()
            if self.overlay:
                if self._model is not None:
                    self._draw_dets(out, dets)
                self._draw_target(out)
                self._draw_hud(out)

            ok, buf = cv2.imencode(
                '.jpg', out, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                with self._lock:
                    self._jpeg = buf.tobytes()

            time.sleep(period)

    # ------------------------------------------------------------ 绘制小工具
    def _panel(self, img, x1, y1, x2, y2, alpha=0.55):
        """半透明暗底。

        原来靠「黑色粗描边 + 彩色细字」压在明亮地面/反光地板上，
        描边和字色互相干扰、糊成一团；改成先铺一层暗底再写单色字。
        """
        h, w = img.shape[:2]
        x1, y1 = max(0, int(x1)), max(0, int(y1))
        x2, y2 = min(w, int(x2)), min(h, int(y2))
        if x2 <= x1 or y2 <= y1:
            return
        roi = img[y1:y2, x1:x2]
        cv2.addWeighted(roi, 1.0 - alpha, np.zeros_like(roi), alpha, 0, roi)

    def _text_block(self, img, lines, x, y, fg, pad=7, lh=21):
        """一块暗底 + 若干行单色字（不再描边），返回块高。"""
        scale = 0.5
        widths = [cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0]
                  for t in lines]
        box_w = (max(widths) if widths else 0) + pad * 2
        box_h = lh * len(lines) + pad
        self._panel(img, x, y, x + box_w, y + box_h)
        for i, text in enumerate(lines):
            cv2.putText(img, text, (x + pad, y + pad + 13 + i * lh),
                        cv2.FONT_HERSHEY_SIMPLEX, scale, fg, 1, cv2.LINE_AA)
        return box_h

    def _label(self, img, text, x, y, fg):
        """框上的小标签：贴边时自动往里收。"""
        scale = 0.5
        tw, th = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0]
        x = max(0, int(x))
        y = max(th + 10, int(y))
        self._panel(img, x, y - th - 8, x + tw + 9, y + 4, alpha=0.66)
        cv2.putText(img, text, (x + 4, y - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, scale, fg, 1, cv2.LINE_AA)

    def _draw_dets(self, img, dets):
        """把推理出来的框画在**当前帧**上（框可能是几百毫秒前的）。"""
        for x1, y1, x2, y2, label, score in dets:
            ok = score >= CONF_MIN
            color = (0, 255, 0) if ok else (170, 170, 170)
            cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)),
                          color, 2 if ok else 1)
            self._label(img, '%s %.2f' % (label, score), x1, y1 - 4, color)

    def _draw_target(self, img):
        """把 /target/state 里的目标框画出来（橙色，和本地推理的绿色区分）。

        ⚠️ 必须检查数据新鲜度：收到过一条 valid=True 之后就永远画框，
        会让画面上的框「卡死」在历史位置（踩过）。
        """
        with self._lock:
            t = self._target
            t_t = self._target_t
        if t is None:
            return

        age = time.monotonic() - t_t
        fresh = age <= self.target_timeout

        if fresh and t.valid:
            cv2.rectangle(img, (int(t.x1), int(t.y1)), (int(t.x2), int(t.y2)),
                          (0, 140, 255), 2)
            self._label(img, '%s %.2f  dx %+.0f' % (t.label, t.score, t.dx_px),
                        t.x1, t.y1 - 4, (0, 140, 255))

        # 目标信息始终显示，方便判断是「没目标」还是「没连上检测节点」
        if not fresh:
            mark = 'DETECTOR LOST  %.1f s' % age
        else:
            mark = ('TARGET  %s  %.2f' % (t.label, t.score)) if t.valid else 'NO TARGET'

        h = img.shape[0]
        self._text_block(img, [mark], 8, h - 34, (0, 140, 255))

    def _draw_hud(self, img):
        h, w = img.shape[:2]
        cx, cy = w // 2, h // 2

        # 三分线（判断目标落在画面哪一段）
        for y in (h // 3, 2 * h // 3):
            cv2.line(img, (0, y), (w, y), (90, 90, 90), 1)
        for x in (w // 3, 2 * w // 3):
            cv2.line(img, (x, 0), (x, h), (90, 90, 90), 1)

        # 中心十字
        cv2.line(img, (cx - 20, cy), (cx + 20, cy), (0, 255, 0), 1)
        cv2.line(img, (cx, cy - 20), (cx, cy + 20), (0, 255, 0), 1)
        cv2.circle(img, (cx, cy), 40, (0, 180, 0), 1)

        with self._lock:
            s = dict(self._stats)

        lines = [
            '%dx%d   recv %.1f fps' % (s['w'], s['h'], s['fps']),
            'infer %.0f ms   boxes %d' % (s['infer_ms'], s['boxes']),
            'age %.0f ms   seq %d' % (s['age_ms'], s['frames']),
        ]
        if s.get('det_age_ms', -1.0) >= 0.0:
            lines.append('dets %.1f s ago' % (s['det_age_ms'] / 1000.0))
        self._text_block(img, lines, 8, 8, (0, 255, 0))

    # --------------------------------------------------------------- flask side
    def _build_app(self):
        logging.getLogger('werkzeug').setLevel(logging.ERROR)
        app = Flask('go2_debug_stream')

        @app.route('/')
        def index():
            return Response(PAGE, mimetype='text/html')

        # `/video` 是调试页内嵌的地址；`/stream` 是 web 前端（index.html）与 API.md
        # 约定的地址。两者指向同一个 MJPEG 生成器，行为完全一致，不能删其中任何一个。
        @app.route('/video')
        @app.route('/stream')
        def video():
            return Response(self._mjpeg(),
                            mimetype='multipart/x-mixed-replace; boundary=frame')

        @app.route('/snapshot')
        def snapshot():
            with self._lock:
                blob = self._jpeg
            if blob is None:
                return Response('no frame yet', status=503)
            return Response(blob, mimetype='image/jpeg')

        @app.route('/status')
        def status():
            with self._lock:
                return jsonify(dict(self._stats))

        return app

    def _mjpeg(self):
        period = 1.0 / max(self.stream_fps, 1.0)
        while not self._stop.is_set():
            with self._lock:
                blob = self._jpeg
            if blob is None:
                time.sleep(0.05)
                continue
            yield (b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                   + str(len(blob)).encode() + b'\r\n\r\n' + blob + b'\r\n')
            time.sleep(period)

    def _serve(self):
        try:
            self._app.run(host=self.host, port=self.port,
                          threaded=True, use_reloader=False, debug=False)
        except Exception as exc:
            self.get_logger().error('flask failed on %s:%d -> %s'
                                    % (self.host, self.port, exc))
            self._stats['warn'] = 'flask: %s' % exc

    def shutdown(self):
        self._stop.set()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DebugStream()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().error('debug stream failed: %s' % exc)
        else:
            print('debug stream failed to start: %s' % exc)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
