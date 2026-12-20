#!/usr/bin/env python3
"""Monocular depth estimation -> PointCloud2 for the RealSense ID F455.

The F455 is a face-authentication device: its dual cameras produce disparity
internally for anti-spoofing, but it never transmits depth, only a UVC RGB
stream. There is no depth API (confirmed by RealSense support and by the
device enumerating with no Z16 format).

This node manufactures depth from a single RGB frame instead:

    /dev/video0 (UVC MJPEG)  ->  Depth Anything V2  ->  metric-scaled depth
                             ->  image + camera_info + depth + PointCloud2

GEOMETRY IS ESTIMATED, NOT MEASURED. Depth Anything V2 predicts *relative*
inverse depth, so a near/far linear stretch is applied to give plausible
metres. Scale is approximate and the absolute values shift whenever the scene
changes. Fine for visualisation; NOT valid for navigation, obstacle avoidance,
metric measurement or collision checking.

The point-cloud maths replicates `depth_image_proc/point_cloud_xyz` exactly
(pinhole back-projection). That package is not installed here and apt needs a
sudo password, so it is done inline. See the companion doc for the apt+launch
route if you prefer the real node.

Usage:
    source /opt/ros/humble/setup.bash
    python3 f455_mono_depth_publisher.py
    python3 f455_mono_depth_publisher.py --ros-args -p near:=0.5 -p far:=6.0 \
        -p stride:=6 -p model:=depth-anything/Depth-Anything-V2-Base-hf
"""
import os

os.environ.setdefault("TOKENIZERS_PARALLELISM", "false")

import time

import cv2
import numpy as np
import rclpy
import torch
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from transformers import AutoImageProcessor, AutoModelForDepthEstimation

ROTATIONS = {
    0: None,
    90: cv2.ROTATE_90_COUNTERCLOCKWISE,
    180: cv2.ROTATE_180,
    270: cv2.ROTATE_90_CLOCKWISE,
}


class MonoDepthPublisher(Node):
    def __init__(self):
        super().__init__('f455_mono_depth')

        # --- capture ---
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('width', 1280)
        self.declare_parameter('height', 704)
        self.declare_parameter('fps', 15)
        self.declare_parameter('rotate', 90)

        # --- model / inference ---
        self.declare_parameter('model', 'depth-anything/Depth-Anything-V2-Small-hf')
        self.declare_parameter('device_torch', 'cuda')
        self.declare_parameter('process_rate', 2.0)

        # --- geometry ---
        self.declare_parameter('near', 0.3)      # metres at the closest point
        self.declare_parameter('far', 5.0)       # metres at the farthest point
        self.declare_parameter('hfov_deg', 59.0)  # F455 mono FOV, datasheet
        self.declare_parameter('stride', 4)      # point-cloud downsample
        self.declare_parameter('frame_id', 'f455_optical')
        self.declare_parameter('parent_frame', 'world')

        self.near = float(self.get_parameter('near').value)
        self.far = float(self.get_parameter('far').value)
        self.stride = max(1, int(self.get_parameter('stride').value))
        self.rotate = int(self.get_parameter('rotate').value)
        self.frame_id = self.get_parameter('frame_id').value

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_img = self.create_publisher(Image, '/f455/color/image_raw', qos)
        self.pub_info = self.create_publisher(CameraInfo, '/f455/color/camera_info', qos)
        self.pub_depth = self.create_publisher(Image, '/f455/depth/image_raw', qos)
        self.pub_pts = self.create_publisher(PointCloud2, '/f455/points', qos)

        self._open_camera()
        self._load_model()
        self._publish_static_tf(self.get_parameter('parent_frame').value)

        self.frames = 0
        self.fails = 0
        period = 1.0 / max(0.2, float(self.get_parameter('process_rate').value))
        self.create_timer(period, self.tick)
        self.create_timer(10.0, self.report)

    # ---------------------------------------------------------------- hardware
    def _open_camera(self):
        dev = self.get_parameter('device').value
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open {dev}')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(self.get_parameter('width').value))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(self.get_parameter('height').value))
        self.cap.set(cv2.CAP_PROP_FPS, int(self.get_parameter('fps').value))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(f'opened {dev} at {w}x{h}')

    def _reopen_camera(self):
        try:
            self.cap.release()
        except Exception:
            pass
        time.sleep(0.5)
        try:
            self._open_camera()
            self.get_logger().info('camera reopened')
        except Exception as e:
            self.get_logger().error(f'reopen failed: {e}')

    # ------------------------------------------------------------------ model
    def _load_model(self):
        name = self.get_parameter('model').value
        want = self.get_parameter('device_torch').value
        self.torch_device = want if (want != 'cuda' or torch.cuda.is_available()) else 'cpu'
        t0 = time.time()
        self.proc = AutoImageProcessor.from_pretrained(name)
        self.model = AutoModelForDepthEstimation.from_pretrained(name).eval()
        self.model.to(self.torch_device)
        self.get_logger().info(
            f'loaded {name} on {self.torch_device} in {time.time() - t0:.1f}s')

    def _publish_static_tf(self, parent):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = parent
        tf.child_frame_id = self.frame_id
        # Rotate the optical frame (x right, y down, z forward) into a standard
        # world frame (x forward, y left, z up) so the cloud stands upright in
        # RViz: RPY(-90, 0, -90). Same convention realsense2_camera uses.
        tf.transform.rotation.x = -0.5
        tf.transform.rotation.y = 0.5
        tf.transform.rotation.z = -0.5
        tf.transform.rotation.w = 0.5
        StaticTransformBroadcaster(self).sendTransform(tf)
        self.get_logger().info(
            f'static TF {parent} -> {self.frame_id} (optical -> world rotation)')

    # ------------------------------------------------------------- inference
    def _estimate(self, rgb):
        """rgb: HxWx3 uint8 RGB -> metric depth map (HxW float32, metres)."""
        h, w = rgb.shape[:2]
        with torch.no_grad():
            inp = self.proc(images=rgb, return_tensors='pt').to(self.torch_device)
            out = self.model(**inp)
            pred = torch.nn.functional.interpolate(
                out.predicted_depth.unsqueeze(1), size=(h, w),
                mode='bicubic', align_corners=False).squeeze()
            inv = pred.float().cpu().numpy()

        # Depth Anything V2 emits inverse-relative depth (larger = closer).
        lo, hi = np.percentile(inv, 2.0), np.percentile(inv, 98.0)
        if hi - lo < 1e-6:
            hi = lo + 1e-6
        norm = np.clip((inv - lo) / (hi - lo), 0.0, 1.0)
        # norm 1 -> near, norm 0 -> far
        return (self.far - norm * (self.far - self.near)).astype(np.float32)

    def _cloud(self, depth, fx, fy, cx, cy, frame_id):
        """Back-project like depth_image_proc/point_cloud_xyz."""
        d = depth[::self.stride, ::self.stride]
        v, u = np.mgrid[0:d.shape[0], 0:d.shape[1]]
        u = (u * self.stride).astype(np.float32)
        v = (v * self.stride).astype(np.float32)
        z = d.reshape(-1)
        xyz = np.empty((z.size, 3), dtype=np.float32)
        xyz[:, 0] = (u.reshape(-1) - cx) * z / fx
        xyz[:, 1] = (v.reshape(-1) - cy) * z / fy
        xyz[:, 2] = z
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = frame_id
        return point_cloud2.create_cloud_xyz32(header, xyz)

    # ------------------------------------------------------------------- main
    def tick(self):
        ok, frame = self.cap.read()
        if not ok or frame is None:
            self.fails += 1
            if self.fails % 5 == 1:
                self.get_logger().warn(f'frame grab failed ({self.fails}), reopening')
                self._reopen_camera()
            return
        self.fails = 0

        rot = ROTATIONS.get(self.rotate)
        if rot is not None:
            frame = cv2.rotate(frame, rot)

        h, w = frame.shape[:2]
        stamp = self.get_clock().now().to_msg()

        # pinhole intrinsics from the horizontal FOV (approximate by design)
        fx = (w / 2.0) / np.tan(np.radians(float(self.get_parameter('hfov_deg').value)) / 2.0)
        fy = fx
        cx, cy = w / 2.0, h / 2.0

        depth = self._estimate(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = self.frame_id
        img.height, img.width = h, w
        img.encoding = 'bgr8'
        img.is_bigendian = 0
        img.step = w * 3
        img.data = frame.tobytes()
        self.pub_img.publish(img)

        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width, info.height = w, h
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.pub_info.publish(info)

        dimg = Image()
        dimg.header.stamp = stamp
        dimg.header.frame_id = self.frame_id
        dimg.height, dimg.width = h, w
        dimg.encoding = '32FC1'
        dimg.is_bigendian = 0
        dimg.step = w * 4
        dimg.data = depth.tobytes()
        self.pub_depth.publish(dimg)

        self.pub_pts.publish(self._cloud(depth, fx, fy, cx, cy, self.frame_id))

        self.frames += 1
        if self.frames % 5 == 1:
            self.get_logger().info(
                f'frame {self.frames}: {w}x{h}, depth {depth.min():.2f}-{depth.max():.2f} m')

    def report(self):
        self.get_logger().info(f'{self.frames} frames published so far')


def main():
    rclpy.init()
    node = None
    try:
        node = MonoDepthPublisher()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node.cap.release()
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
