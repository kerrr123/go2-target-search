"""RealSense D435i color/depth publisher for ROS 2 Foxy.

Why this package exists
-----------------------
realsense-ros has no Foxy binaries (Foxy is EOL) and building it on the Jetson
requires librealsense kernel patches. This node talks to ``pyrealsense2``
directly (already installed on the Jetson via apt librealsense2 2.54.2) and
publishes plain ``sensor_msgs`` -- which is all the downstream detection /
servo nodes need.

Architecture
------------
A daemon thread calls ``wait_for_frames()`` (blocking, ~30 fps, no frame loss)
and keeps only the newest frame in a slot. A ROS timer publishes whatever is in
that slot. This is the standard "latest frame" pattern: a slow consumer can
never make the capture backlog up.

Performance note (measured on this Jetson, 2026-12)
---------------------------------------------------
Assigning a Python ``bytes`` object to ``sensor_msgs/Image.data`` costs ~181 ms
for a 640x480x3 frame (rclpy validates each of the 921600 elements), which caps
the node at ~5.5 Hz no matter what the timer period is. Assigning an
``array.array('B')`` instead is a plain memcpy (~0 ms), giving >1000 Hz head
room. So this node keeps a preallocated ``array.array('B')`` buffer and updates
it in place. Do not "simplify" this back to ``msg.data = img.tobytes()``.

Published topics (``topic_prefix`` defaults to ``/d435i``)
    <prefix>/color/image_raw                    sensor_msgs/Image      bgr8
    <prefix>/color/camera_info                  sensor_msgs/CameraInfo
    <prefix>/color/image_raw/compressed         sensor_msgs/CompressedImage  (optional)
    <prefix>/aligned_depth_to_color/image_raw   sensor_msgs/Image      16UC1 (optional)

The default prefix deliberately avoids ``/camera/...`` because the Go2 onboard
camera service (``go2_camera.service``) already publishes
``/camera/color/image_raw`` on this machine.
"""

import array
import threading
import time

import numpy as np
import rclpy
import pyrealsense2 as rs
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

try:
    import cv2
except ImportError:                              # compressed output is optional
    cv2 = None


def make_qos(reliability, depth):
    qos = QoSProfile(depth=max(int(depth), 1))
    qos.history = HistoryPolicy.KEEP_LAST
    qos.reliability = (ReliabilityPolicy.BEST_EFFORT
                       if str(reliability).lower().startswith('best')
                       else ReliabilityPolicy.RELIABLE)
    qos.durability = DurabilityPolicy.VOLATILE
    return qos


class D435iCamera(Node):
    def __init__(self):
        super().__init__('d435i_camera')

        self.width = int(self.declare_parameter('width', 640).value)
        self.height = int(self.declare_parameter('height', 480).value)
        self.fps = int(self.declare_parameter('fps', 30).value)
        self.publish_rate = float(self.declare_parameter('publish_rate', 0.0).value)
        self.prefix = str(self.declare_parameter('topic_prefix', '/d435i').value).rstrip('/')
        self.frame_id = str(self.declare_parameter('frame_id',
                                                   'camera_color_optical_frame').value)
        self.serial = str(self.declare_parameter('serial', '').value)
        self.enable_depth = bool(self.declare_parameter('enable_depth', False).value)
        self.align_depth = bool(self.declare_parameter('align_depth', True).value)
        self.publish_compressed = bool(self.declare_parameter('publish_compressed', False).value)
        self.compressed_every_n = max(
            int(self.declare_parameter('compressed_every_n', 10).value), 1)
        self.jpeg_quality = int(self.declare_parameter('jpeg_quality', 80).value)
        self.qos_reliability = str(
            self.declare_parameter('qos_reliability', 'reliable').value)
        self.qos_depth = int(self.declare_parameter('qos_depth', 1).value)
        self.log_every_s = float(self.declare_parameter('log_every_s', 10.0).value)

        if self.publish_rate <= 0.0:
            self.publish_rate = float(self.fps)

        self._lock = threading.Lock()
        self._latest_color = None
        self._latest_depth = None
        self._latest_seq = 0
        self._published_seq = -1
        self._stop = threading.Event()

        self._captured = 0
        self._published = 0
        self._stat_t0 = time.monotonic()

        self._start_pipeline()

        qos = make_qos(self.qos_reliability, self.qos_depth)
        self.pub_img = self.create_publisher(Image, self.prefix + '/color/image_raw', qos)
        self.pub_info = self.create_publisher(
            CameraInfo, self.prefix + '/color/camera_info', qos)

        self.pub_jpeg = None
        if self.publish_compressed:
            if cv2 is None:
                self.get_logger().warning('publish_compressed=true but cv2 missing; disabled')
            else:
                self.pub_jpeg = self.create_publisher(
                    CompressedImage, self.prefix + '/color/image_raw/compressed', qos)

        self.pub_depth = None
        if self.enable_depth:
            self.pub_depth = self.create_publisher(
                Image, self.prefix + '/aligned_depth_to_color/image_raw', qos)

        # ---- reusable message objects + array.array buffers (see perf note) ----
        self._raw_msg = Image()
        self._raw_msg.header.frame_id = self.frame_id
        self._raw_msg.encoding = 'bgr8'
        self._raw_msg.is_bigendian = False
        self._raw_msg.height = self.cam_h
        self._raw_msg.width = self.cam_w
        self._raw_msg.step = self.cam_w * 3

        self._depth_msg = None
        if self.pub_depth is not None:
            self._depth_msg = Image()
            self._depth_msg.header.frame_id = self.frame_id
            self._depth_msg.encoding = '16UC1'
            self._depth_msg.is_bigendian = False
            self._depth_msg.height = self.cam_h
            self._depth_msg.width = self.cam_w
            self._depth_msg.step = self.cam_w * 2

        self._info_msg = self._make_info()

        self.create_timer(1.0 / max(self.publish_rate, 1.0), self._on_tick)
        self.create_timer(1.0, self._on_info)

        self._thread = threading.Thread(target=self._capture_loop,
                                        name='d435i-capture', daemon=True)
        self._thread.start()

        self.get_logger().info(
            'D435i ready: %dx%d@%d camera / %.1f Hz publish -> %s  '
            'fx=%.2f fy=%.2f cx=%.2f cy=%.2f  depth=%s compressed=%s qos=%s'
            % (self.width, self.height, self.fps, self.publish_rate, self.prefix,
               self.fx, self.fy, self.cx, self.cy,
               self.enable_depth, self.pub_jpeg is not None, self.qos_reliability))

    # ------------------------------------------------------------------ setup
    def _start_pipeline(self):
        cfg = rs.config()
        if self.serial:
            cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color, self.width, self.height,
                          rs.format.bgr8, self.fps)
        if self.enable_depth:
            cfg.enable_stream(rs.stream.depth, self.width, self.height,
                              rs.format.z16, self.fps)

        self.pipe = rs.pipeline()
        self.profile = self.pipe.start(cfg)

        intr = (self.profile.get_stream(rs.stream.color)
                .as_video_stream_profile().get_intrinsics())
        self.fx, self.fy = float(intr.fx), float(intr.fy)
        self.cx, self.cy = float(intr.ppx), float(intr.ppy)
        self.cam_w, self.cam_h = int(intr.width), int(intr.height)
        self.dist = [float(c) for c in intr.coeffs]

        self.aligner = (rs.align(rs.stream.color)
                        if (self.enable_depth and self.align_depth) else None)

        dev = self.profile.get_device()
        self.get_logger().info('device: %s serial=%s usb=%s fw=%s' % (
            dev.get_info(rs.camera_info.name),
            dev.get_info(rs.camera_info.serial_number),
            dev.get_info(rs.camera_info.usb_type_descriptor),
            dev.get_info(rs.camera_info.firmware_version)))

    # --------------------------------------------------------- capture thread
    def _capture_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                frames = self.pipe.wait_for_frames(1000)
            except Exception as exc:
                if not self._stop.is_set():
                    self.get_logger().error('wait_for_frames failed: %s' % exc)
                    time.sleep(1.0)
                continue

            if self.aligner is not None:
                try:
                    frames = self.aligner.process(frames)
                except Exception as exc:
                    self.get_logger().warning('align failed: %s' % exc)
                    continue

            color = frames.get_color_frame()
            if not color:
                continue

            img = np.asanyarray(color.get_data()).copy()
            depth = None
            if self._depth_msg is not None:
                df = frames.get_depth_frame()
                if df:
                    depth = np.asanyarray(df.get_data()).copy()

            with self._lock:
                self._latest_color = img
                self._latest_depth = depth
                self._latest_seq += 1
                self._captured += 1

    # ------------------------------------------------------- publish callbacks
    def _on_tick(self):
        with self._lock:
            if self._latest_color is None or self._latest_seq == self._published_seq:
                return
            img = self._latest_color
            depth = self._latest_depth
            seq = self._latest_seq
            self._published_seq = seq

        stamp = self.get_clock().now().to_msg()
        h, w = img.shape[:2]

        # array.array is the only fast path for a uint8[] field: assigning bytes
        # costs ~181 ms per 640x480x3 frame (per-element validation), and
        # bytes cannot be slice-assigned into an array either.
        m = self._raw_msg
        if m.height != h or m.width != w:
            m.height = h
            m.width = w
            m.step = w * 3
        m.data = array.array('B', img.tobytes())
        m.header.stamp = stamp
        self.pub_img.publish(m)
        self._published += 1

        if self.pub_jpeg is not None and seq % self.compressed_every_n == 0:
            ok, buf = cv2.imencode('.jpg', img,
                                   [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                jm = CompressedImage()
                jm.header.stamp = stamp
                jm.header.frame_id = self.frame_id
                jm.format = 'jpeg'
                jm.data = buf.tobytes()
                self.pub_jpeg.publish(jm)

        if self._depth_msg is not None and depth is not None:
            dm = self._depth_msg
            if dm.height != depth.shape[0] or dm.width != depth.shape[1]:
                dm.height = depth.shape[0]
                dm.width = depth.shape[1]
                dm.step = depth.shape[1] * 2
            dm.data = array.array('B', depth.tobytes())
            dm.header.stamp = stamp
            self.pub_depth.publish(dm)

    def _on_info(self):
        self._info_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub_info.publish(self._info_msg)

        now = time.monotonic()
        dt = now - self._stat_t0
        if dt >= self.log_every_s:
            with self._lock:
                captured = self._captured
            self.get_logger().info(
                'capture %.1f fps  publish %.1f fps'
                % (captured / dt, self._published / dt))
            self._captured = 0
            self._published = 0
            self._stat_t0 = now

    def _make_info(self):
        ci = CameraInfo()
        ci.header.frame_id = self.frame_id
        ci.width = self.cam_w
        ci.height = self.cam_h
        ci.distortion_model = 'plumb_bob'
        ci.d = list(self.dist)
        ci.k = [self.fx, 0.0, self.cx,
                0.0, self.fy, self.cy,
                0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0]
        ci.p = [self.fx, 0.0, self.cx, 0.0,
                0.0, self.fy, self.cy, 0.0,
                0.0, 0.0, 1.0, 0.0]
        return ci

    # -------------------------------------------------------------- teardown
    def shutdown_pipeline(self):
        self._stop.set()
        pipe = getattr(self, 'pipe', None)
        if pipe is not None:
            try:
                pipe.stop()
            except Exception:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = D435iCamera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().error('d435i_camera failed: %s' % exc)
        else:
            print('d435i_camera failed to start: %s' % exc)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.shutdown_pipeline()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
