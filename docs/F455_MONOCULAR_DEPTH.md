# F455 monocular depth → PointCloud2 → RViz2

Manufacturing a point cloud for a camera that has no depth sensor, using
**Depth Anything V2** on the RGB stream.

Last verified: 2026-11-27, ROS 2 Humble, RTX 4050 Laptop GPU.

Run all commands from the root of this repository.

---

## 0. Read this first — what the numbers mean

> **The geometry is estimated, not measured.** Depth Anything V2 predicts
> *relative inverse* depth. A near/far linear stretch is applied to turn that into
> plausible metres, so the scale is approximate and shifts whenever the scene
> changes. This is fine for **visualisation**. It is **not** valid for navigation,
> obstacle avoidance, metric measurement, or collision checking.

This matters because the F455 genuinely has no depth output: its two cameras
produce disparity internally for anti-spoofing, which is never converted to depth,
and only the processed RGB stream is transmitted to the host.

---

## 1. Pipeline

```
/dev/video0  (UVC MJPEG 1280x704 @15)
      │  OpenCV, rotate 90° CCW (camera is mounted portrait)
      ▼
Depth Anything V2 Small  (GPU, ~0.40 s/frame)
      │  inverse-relative depth → percentile-normalised → near/far metres
      ▼
 ┌─────────────────────────────────────────────────┐
 │ /f455/color/image_raw     bgr8                  │
 │ /f455/color/camera_info   pinhole fx,fy,cx,cy   │
 │ /f455/depth/image_raw     32FC1 metres          │
 │ /f455/points              PointCloud2 (stride)  │
 └─────────────────────────────────────────────────┘
```

The point cloud is built by pinhole back-projection, i.e. exactly what
`depth_image_proc/point_cloud_xyz` does:

```
X = (u - cx) * Z / fx
Y = (v - cy) * Z / fy
Z = depth(u, v)
```

`depth_image_proc` is **not installed** on this machine and `apt` requires a sudo
password, so the maths is inlined in the node. See §8 to use the real ROS node.

---

## 2. Run it

```bash
source /opt/ros/humble/setup.bash

# Terminal 1 — capture + inference + publish
python3 scripts/f455_mono_depth_publisher.py

# Terminal 2 — visualise
rviz2 -d rviz/f455_depth.rviz
```

Stop:

```bash
pkill -f f455_mono_depth
pkill -f rviz2
```

---

## 3. Requirements (already present on this machine)

| Component | Version |
| --- | --- |
| torch | 2.7.0 (CUDA, RTX 4050 6 GB) |
| transformers | 5.20.2 |
| opencv | 5.0.0 |
| Model | `depth-anything/Depth-Anything-V2-Small-hf` (~100 MB) |

The model downloads on the first run into the default Hugging Face cache
(`~/.cache/huggingface`). To keep it somewhere else, set `HF_HOME` first:

```bash
export HF_HOME=/path/to/hf_cache
```

---

## 4. Topics

| Topic | Type | Notes |
| --- | --- | --- |
| `/f455/color/image_raw` | `sensor_msgs/Image` | `bgr8`, 704×1280 after rotation |
| `/f455/color/camera_info` | `sensor_msgs/CameraInfo` | `plumb_bob`, zero distortion |
| `/f455/depth/image_raw` | `sensor_msgs/Image` | `32FC1`, metres, **estimated** |
| `/f455/points` | `sensor_msgs/PointCloud2` | 56,320 points at `stride:=4` |

All publishers use **RELIABLE**, so RViz's default QoS matches. A static TF
`world → f455_optical` is broadcast with the standard optical→world rotation
(RPY −90, 0, −90°) so the cloud stands upright.

---

## 5. Parameters

```bash
python3 scripts/f455_mono_depth_publisher.py --ros-args \
  -p near:=0.5 -p far:=6.0 -p stride:=6 -p process_rate:=2.0 \
  -p model:=depth-anything/Depth-Anything-V2-Base-hf
```

| Param | Default | Notes |
| --- | --- | --- |
| `device` | `/dev/video0` | UVC node |
| `width`, `height`, `fps` | 1280, 704, 15 | MJPG capture mode |
| `rotate` | 90 | 0/90/180/270. 90 (CCW) puts this camera upright |
| `model` | `...-Small-hf` | `Base-hf` (~400 MB) and `Large-hf` (~1.3 GB) are better but slower |
| `device_torch` | `cuda` | Falls back to CPU automatically if CUDA is absent |
| `process_rate` | 2.0 | Timer rate; inference is the real limit |
| `near`, `far` | 0.3, 5.0 | Metres at the closest / farthest percentile (2 %, 98 %) |
| `hfov_deg` | 59.0 | F455 mono HFOV from the datasheet; sets `fx = (W/2)/tan(hfov/2)` |
| `stride` | 4 | Point subsampling; 4 → 56k points, 6 → 25k, 8 → 14k |
| `frame_id` | `f455_optical` | Cloud frame |
| `parent_frame` | `world` | Parent for the static TF |

---

## 6. Verify

```bash
source /opt/ros/humble/setup.bash

ros2 topic list | grep f455
ros2 topic echo /f455/points --once --field width      # 56320
ros2 topic hz /f455/depth/image_raw
```

Measured: **~2 Hz** (5 frames per 2.5 s, no dropped grabs), inference **0.40 s**
per frame on the RTX 4050.

Note: `ros2 topic hz /f455/points` can under-report (it showed 0.4 Hz once) because
each cloud is 56k points plus a 3.6 MB depth image — the CLI subscriber lags rather
than the publisher. Judge the rate from the node log instead.

---

## 7. RViz2 settings

```bash
rviz2 -d rviz/f455_depth.rviz
```

| Setting | Value | Why |
| --- | --- | --- |
| Fixed Frame | `world` | Cloud is published in `f455_optical`; the static TF rotates it upright |
| Topic | `/f455/points` | Estimated cloud |
| Color Transformer | `AxisColor` | Only `x/y/z` fields exist; colour maps distance |
| Size (m) | 0.03 | Smaller points vanish at this density |
| Decay Time | 0 | Cloud is regenerated each frame; a long decay smears it |
| View | Orbit, distance 5.5, focal (2, 0, 0.5), pitch 0.45, yaw 2.2 | Frames a scene 0.3–5 m ahead |

Screenshot of the working result: [`d421_rviz_check.png`](../images/d421_rviz_check.png) is the depth camera; the
F455 result is **[`f455_rviz_check.png`](../images/f455_rviz_check.png)**.

---

## 8. Using the real `depth_image_proc` node instead

Install (needs sudo):

```bash
sudo apt install ros-humble-depth-image-proc
```

Then convert the published depth image into a cloud with the official node:

```bash
ros2 run depth_image_proc point_cloud_xyz_node --ros-args \
  -r image_rect:=/f455/depth/image_raw \
  -r camera_info:=/f455/color/camera_info \
  -r points:=/f455/points_dp
```

The node already publishes the `32FC1` depth image and matching `camera_info`, so
this is a drop-in replacement for the inline maths. Output is numerically the same,
minus the `stride` downsampling — expect ~900k points, so add a VoxelGrid filter.

---

## 9. Limitations

1. **No metric scale.** `near`/`far` are a linear stretch of a relative field, not
   calibration. If you measure 2.0 m in RViz, the true distance may be 1.2 m or
   3 m. Re-tuning `near`/`far` only rescales, it does not make it accurate.
2. **No temporal consistency.** Frames are processed independently, so geometry
   shimmers between frames. There is no smoothing or temporal model here.
3. **Thin structures and textureless walls** get poor depth; the model is trained
   on internet images, not on this sensor.
4. **Known-bad for downstream autonomy.** Do not feed this to Nav2, costmaps, or
   collision checks.
5. Resolution after rotation is portrait 704×1280, which the model resizes
   internally — fine, but it caps fine detail.

For actual metric geometry, use a real depth camera (the D421 workflow in
`D421_ROS2_POINTCLOUD.md`, or a D455).

---

## 10. Troubleshooting

| Symptom | Fix |
| --- | --- |
| `cannot open /dev/video0` | Another process holds the camera: `pgrep -af ffmpeg`, or an open `realsense-viewer` |
| Model download fails | Check `HF_HOME` is writable; verify `python3 -c "import urllib.request;urllib.request.urlopen('https://huggingface.co')"` |
| Slow (CPU fallback) | `nvidia-smi` should list the RTX 4050; check `-p device_torch:=cuda` |
| Cloud upside down / sideways | Change `-p rotate:=` (270 is the other 90° option) |
| Cloud looks flat / squashed | Expected — monocular relative depth. Adjust `near`/`far` to change contrast |
| Disk full during model download | Root filesystem had ~9.8 GB free; `Small-hf` is ~100 MB, `Large-hf` ~1.3 GB |
| Grab failures | The node reopens the camera automatically after 5 consecutive failures |

---

## 11. Files

| Path | Purpose |
| --- | --- |
| `scripts/f455_mono_depth_publisher.py` | Capture + Depth Anything V2 + publish |
| `rviz/f455_depth.rviz` | RViz2 config (world frame, AxisColor) |
| `images/f455_rviz_check.png` | Verified screenshot |
| `~/.cache/huggingface/` | Model cache (or `$HF_HOME`), not in this repo |
