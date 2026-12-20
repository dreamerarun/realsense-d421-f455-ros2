#!/usr/bin/env python3
"""D421 -> ROS 2 PointCloud2 publisher tuned for a degraded USB 2.0 link.

Why this exists
---------------
realsense2_camera (the official wrapper) receives zero frames on this machine's
USB 2.0 link, while talking to librealsense directly still yields a trickle of
frames. This node therefore bypasses the wrapper and drives the camera itself.

It publishes on the SAME topic the wrapper would use, so RViz, rosbridge and
Foxglove configs keep working:
    /camera/depth/color/points      sensor_msgs/PointCloud2   (RELIABLE)

It also publishes the static TF the wrapper would normally provide, so the
cloud renders in RViz without a separate robot_state_publisher:
    camera_link -> camera_depth_optical_frame

Usage:
    source /opt/ros/humble/setup.bash
    python3 d421_usb2_publisher.py
    python3 d421_usb2_publisher.py --ros-args -p width:=640 -p height:=480 -p fps:=6 \
        -p decimation:=2 -p emitter:=false

USB 2.0 stall workaround
------------------------
On this machine the camera delivers a burst of ~5 frames after each stream
start and then goes silent (no kernel errors; V4L2 stalls identically, and
usbfs_memory_mb / autosuspend / emitter changes made no difference). The node
therefore watches for a stall and restarts the pipeline, which reliably yields
another burst. Measured throughput: ~1.2 fps at stall_timeout=1.5s.

Lowering stall_timeout below ~1s makes it WORSE (pipeline start latency is
~0.9s, so the restart happens before the first frame ever arrives).

Notes:
* auto_exposure=false made the stream stall completely on this link, so it is
  left ON by default. `emitter` defaults to true for the same reason: turning
  the IR projector off did not help here and costs depth quality.
* Only one process can own the camera. Close realsense-viewer first.
* This is a software band-aid. ~1.2 fps is a link problem, not a ROS problem:
  the camera is on a 480 Mbps USB 2.0 connection. A USB 3 port/cable restores
  full rate and makes this node unnecessary (use realsense2_camera instead).
"""
import time

import numpy as np
import pyrealsense2 as rs
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

# 480x270 is the lowest-bandwidth Z16 mode the D421 offers at a sane rate.
PREFERRED = [(480, 270, 6), (640, 480, 6), (848, 480, 6), (1280, 720, 6),
             (640, 480, 15), (640, 360, 30), (480, 270, 30)]


def depth_modes(dev):
    modes = set()
    for sensor in dev.query_sensors():
        for p in sensor.get_stream_profiles():
            if p.stream_type() == rs.stream.depth and p.format() == rs.format.z16:
                vp = p.as_video_stream_profile()
                modes.add((vp.width(), vp.height(), vp.fps()))
    return modes


class D421Publisher(Node):
    def __init__(self):
        super().__init__('d421_publisher')

        self.declare_parameter('width', 480)
        self.declare_parameter('height', 270)
        self.declare_parameter('fps', 6)
        self.declare_parameter('decimation', 2)
        self.declare_parameter('stall_timeout', 1.5)
        self.declare_parameter('emitter', True)
        self.declare_parameter('frame_id', 'camera_depth_optical_frame')
        self.declare_parameter('parent_frame', 'camera_link')
        self.declare_parameter('topic', '/camera/depth/color/points')

        self.frame_id = self.get_parameter('frame_id').value
        topic = self.get_parameter('topic').value

        # RELIABLE matches what realsense2_camera publishes here (verified with
        # `ros2 topic info -v`), so RViz's default "Reliable" setting works.
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(PointCloud2, topic, qos)

        devs = rs.context().query_devices()
        if len(devs) == 0:
            raise RuntimeError('No RealSense device found')
        dev = devs[0]
        self.get_logger().info(
            f'{dev.get_info(rs.camera_info.name)}  serial='
            f'{dev.get_info(rs.camera_info.serial_number)}  usb='
            f'{dev.get_info(rs.camera_info.usb_type_descriptor)}')

        modes = depth_modes(dev)
        if not modes:
            raise RuntimeError('device reports no z16 depth modes')

        w = int(self.get_parameter('width').value)
        h = int(self.get_parameter('height').value)
        f = int(self.get_parameter('fps').value)
        candidates = [(w, h, f)] if (w, h, f) in modes else \
            [m for m in PREFERRED if m in modes] + sorted(modes)

        self.pipe = None
        self.mode = None
        for mw, mh, mfps in candidates:
            pipe = rs.pipeline()
            cfg = rs.config()
            cfg.enable_stream(rs.stream.depth, mw, mh, rs.format.z16, mfps)
            try:
                pipe.start(cfg)
            except RuntimeError as e:
                self.get_logger().warn(f'{mw}x{mh}@{mfps} failed: {e}')
                continue
            self.pipe, self.mode = pipe, (mw, mh, mfps)
            self.get_logger().info(f'streaming depth {mw}x{mh}@{mfps}')
            break
        if self.pipe is None:
            raise RuntimeError('no depth mode could be started')

        self.stall_timeout = float(self.get_parameter('stall_timeout').value)
        self.last_frame = time.time()
        self.restarts = 0

        emitter = bool(self.get_parameter('emitter').value)
        for sensor in self.pipe.get_active_profile().get_device().query_sensors():
            if sensor.supports(rs.option.emitter_enabled):
                sensor.set_option(rs.option.emitter_enabled, 1 if emitter else 0)
        self.get_logger().info(f'IR emitter {"on" if emitter else "off"}')

        self.pc = rs.pointcloud()
        mag = int(self.get_parameter('decimation').value)
        self.decimate = None
        if mag > 1:
            self.decimate = rs.decimation_filter()
            self.decimate.set_option(rs.option.filter_magnitude, mag)
            self.get_logger().info(f'decimation magnitude {mag}')

        self._publish_static_tf(self.get_parameter('parent_frame').value)

        self.sent = 0
        self.dropped = 0
        # 20 Hz poll: frames on this link arrive irregularly, so poll rather
        # than assume the nominal FPS.
        self.create_timer(0.05, self.tick)
        self.create_timer(10.0, self.report)

    def _publish_static_tf(self, parent: str):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = parent
        tf.child_frame_id = self.frame_id
        # Same rotation realsense2_camera uses for <sensor>_optical_frame:
        # x-forward, y-left, z-up  (RPY -90, 0, -90 deg).
        tf.transform.rotation.x = -0.5
        tf.transform.rotation.y = 0.5
        tf.transform.rotation.z = -0.5
        tf.transform.rotation.w = 0.5
        StaticTransformBroadcaster(self).sendTransform(tf)
        self.get_logger().info(f'static TF {parent} -> {self.frame_id}')

    def _restart(self):
        """Re-open the stream, which is what makes the camera send frames again."""
        try:
            self.pipe.stop()
        except Exception:
            pass
        mw, mh, mfps = self.mode
        for attempt in range(3):
            pipe = rs.pipeline()
            cfg = rs.config()
            cfg.enable_stream(rs.stream.depth, mw, mh, rs.format.z16, mfps)
            try:
                pipe.start(cfg)
            except RuntimeError as e:
                self.get_logger().warn(f'restart attempt {attempt + 1} failed: {e}')
                time.sleep(0.5)
                continue
            self.pipe = pipe
            self.restarts += 1
            self.last_frame = time.time()
            return
        self.get_logger().error('could not restart the stream')

    def tick(self):
        if time.time() - self.last_frame > self.stall_timeout:
            self.get_logger().info(
                f'no frames for {self.stall_timeout:.1f}s, restarting stream '
                f'(restart #{self.restarts + 1})', throttle_duration_sec=1.0)
            self._restart()
            return

        try:
            frames = self.pipe.poll_for_frames()
        except RuntimeError as e:
            self.get_logger().warn(f'poll failed: {e}', throttle_duration_sec=5.0)
            self._restart()
            return
        if frames.size() == 0:
            self.dropped += 1
            return

        depth = frames.get_depth_frame()
        if not depth:
            return
        self.last_frame = time.time()
        if self.decimate:
            depth = self.decimate.process(depth)

        pts = self.pc.calculate(depth)
        verts = np.asanyarray(pts.get_vertices()).view(np.float32).reshape(-1, 3)
        verts = verts[verts[:, 2] > 0]          # drop invalid returns like RViz does

        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id
        self.pub.publish(point_cloud2.create_cloud_xyz32(header, verts))
        self.sent += 1
        self.get_logger().info(f'cloud {self.sent}: {verts.shape[0]} points')

    def report(self):
        if self.sent == 0:
            self.get_logger().warn(
                'no frames in 10s - the USB link is not delivering. '
                'Try a different USB-C cable or port (see README).')
        else:
            self.get_logger().info(
                f'published {self.sent} clouds total, {self.restarts} stream '
                f'restarts, {self.dropped} empty polls')


def main():
    rclpy.init()
    node = None
    try:
        node = D421Publisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.pipe.stop()
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
