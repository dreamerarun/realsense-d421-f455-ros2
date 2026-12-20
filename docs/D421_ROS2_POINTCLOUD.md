# Intel RealSense D421 → ROS 2 Humble → RViz2

Documentation for streaming the D421 depth point cloud into ROS 2 on this machine
(USB 2.0 link) and visualising it in RViz2.

Last verified: 2026-11-27 on an ASUS ROG Zephyrus G16 GU603VU (Ubuntu 22.04.5, ROS 2 Humble).

Run all commands from the root of this repository.

---

## 1. TL;DR — how to run it

```bash
source /opt/ros/humble/setup.bash

# Terminal 1: publish the point cloud
python3 scripts/d421_usb2_publisher.py

# Terminal 2: visualise
rviz2 -d rviz/d421_cloud.rviz
```

Stop everything:

```bash
pkill -f d421_usb2_publisher
pkill -f rviz2
```

Expected result: a coloured point cloud (~31,800 points) updating about once per
second in RViz2. See [`d421_rviz_check.png`](../images/d421_rviz_check.png) for what it looks like.

---

## 2. Verified environment

| Item | Value |
| --- | --- |
| OS | Ubuntu 22.04.5 LTS |
| ROS | Humble |
| librealsense2 | 2.59.2 (apt + `ros-humble-librealsense2`) |
| realsense-ros | 4.59.2 (apt `ros-humble-realsense2-camera`) |
| Camera | RealSense D421, FW `5.17.0.10`, PID `0x1155` |
| USB link | **480 Mbps (USB 2.0)**, `version 2.10`, `bMaxPower` 496 mA |
| Kernel | 6.8.0-149-generic, patched `uvcvideo` from `librealsense2-dkms` 1.3.33 |
| udev rules | `/lib/udev/rules.d/60-librealsense2-udev-rules.rules` |

**No driver or ROS package upgrade is required.** The D421 enumerates and streams
in librealsense 2.59.2 and is handled by the generic D400 code path — there are no
D421-specific flags.

---

## 3. Files created

| Path | Purpose |
| --- | --- |
| `scripts/d421_usb2_publisher.py` | Publishes `/camera/depth/color/points` and the static TF |
| `rviz/d421_cloud.rviz` | RViz2 config (Fixed Frame, AxisColor, view) |
| `scripts/realsense_cloud_subscriber.py` | NumPy subscriber that prints point counts |
| `images/d421_rviz_check.png` | Screenshot proving the visual check passed |

---

## 4. The actual problem: the USB 2.0 link stalls

The camera is connected at **480 Mbps**, and on this link it delivers a **burst of
~5 frames after each stream start, then goes silent**. This is not a ROS problem.

Evidence gathered:

| Test | Result |
| --- | --- |
| All depth profiles, 256×144 → 1280×720, 6–90 fps | 3–6 frames then stall (best 0.58 fps) |
| IR-only stream | same stall |
| V4L2 direct (`ffmpeg -f v4l2 -i /dev/video0`) | **0 frames** |
| `realsense2_camera` wrapper | **0 frames**, "Frames didn't arrived within 5 seconds" |
| Direct librealsense (`pyrealsense2`) | trickle — enough to publish |
| Kernel log during streaming | no URB / ENOMEM / xhci errors |
| `usbfs_memory_mb` 16 → 1024 | no change (reverted to 16) |
| USB autosuspend → off | no change |
| IR emitter off | no change |
| Auto-exposure off | **worse** — stream stalls completely |

Because V4L2 stalls identically while the kernel reports no transfer errors, the
fault sits below ROS and below librealsense: the device stops sending once its
initial buffers are consumed. That is why the official wrapper — which waits for
frames and gives up — publishes nothing at all.

The likely physical cause is a USB 2.0-only USB-C cable (or a hub/port that cannot
supply the requested 496 mA). A healthy D400 on USB 2 manages 15–30 fps at
480×270; this link manages ~0.6.

### The workaround

`d421_usb2_publisher.py` drives librealsense directly and **detects the stall and
restarts the pipeline**, which reliably returns another burst.

Measured: bursts of ~5 frames, `ros2 topic hz` ≈ **0.96–2.3 Hz** average,
**~1.2 fps sustained**, 31,800 points per cloud, z-range 0.59–2.93 m.

---

## 5. The publisher

Publishes on the **same topic the official wrapper uses**, so existing RViz,
rosbridge and Foxglove configs keep working:

```
/camera/depth/color/points      sensor_msgs/PointCloud2      RELIABLE / VOLATILE
```

It also broadcasts the static TF `camera_link → camera_depth_optical_frame`
(rotation RPY −90, 0, −90°), so RViz renders the cloud without
`robot_state_publisher`. The `color` in the topic name is historical naming in
realsense-ros and does not imply an RGB sensor.

### Run

```bash
source /opt/ros/humble/setup.bash
python3 scripts/d421_usb2_publisher.py
```

### Parameters

```bash
python3 scripts/d421_usb2_publisher.py --ros-args \
  -p width:=480 -p height:=270 -p fps:=6 \
  -p decimation:=2 -p stall_timeout:=1.5 -p emitter:=true
```

| Param | Default | Notes |
| --- | --- | --- |
| `width`, `height`, `fps` | 480, 270, 6 | Falls back to the next supported mode automatically |
| `decimation` | 2 | Output pixels halve per step; 2 → ~31.8k points, 3 → ~14k |
| `stall_timeout` | 1.5 | **Must stay ≥ ~1.2 s.** 0.8 s measured 0.5 fps, 0.6 s measured **0 fps** (pipeline start takes ~0.9 s, so a tighter timeout restarts before the first frame arrives) |
| `emitter` | true | IR projector; turning it off did not help on this link |
| `frame_id` | `camera_depth_optical_frame` | Frame attached to the cloud |
| `parent_frame` | `camera_link` | Parent for the static TF |
| `topic` | `/camera/depth/color/points` | Change if you must avoid the default name |

---

## 6. Verify it works

```bash
source /opt/ros/humble/setup.bash

ros2 topic list | grep points
#   /camera/depth/color/points

ros2 topic hz /camera/depth/color/points
#   average rate: ~0.96 ... 2.3   (bursty: min 0.15s, max ~3.5s)

ros2 topic echo /camera/depth/color/points --once --field width
#   31836

ros2 topic info /camera/depth/color/points -v
#   Publisher count: 1 ... Reliability: RELIABLE, Durability: VOLATILE
```

Do **not** echo the whole cloud — it is ~32k points and floods the terminal. Use
`--field header`, `--field width`, or `--no-arr`.

Check TF:

```bash
ros2 topic echo /tf_static --once | grep -E "frame_id|child_frame_id"
#   frame_id: camera_link
#   child_frame_id: camera_depth_optical_frame
```

---

## 7. RViz2 setup

```bash
rviz2 -d rviz/d421_cloud.rviz
```

Settings in that file:

| Setting | Value | Why |
| --- | --- | --- |
| Fixed Frame | `camera_depth_optical_frame` | `camera_link` also works (TF verified), but the cloud then runs along +x from the origin and appears off-screen until you orbit |
| Topic | `/camera/depth/color/points` | Same as the wrapper |
| Reliability | Reliable | Publisher is RELIABLE, so RViz's default matches. Best Effort would also work |
| Color Transformer | **AxisColor** | Fields are exactly `['x','y','z']` — no RGB or intensity channel exists |
| Size (m) | 0.02 | 0.006 was too faint at 5 m viewing distance |
| Decay Time | 3 s | Must exceed the ~3.5 s gap between bursts or the cloud flickers |
| View | Orbit, distance 5.2, focal (0, 0, 1.7), pitch 0.62, yaw 0.75 | Frames the 0.59–2.93 m cloud |

**Why RViz showed only the grid at first:** the display was correctly subscribed,
but the default Orbit view was framed at the origin 2.2 m away while the cloud sits
0.59–2.93 m down the optical z axis. The points were rendering outside the frustum.
Reframing fixed it — no QoS or TF problem.

---

## 8. The official wrapper (only for USB 3)

Once the camera negotiates SuperSpeed, drop the workaround and use realsense-ros:

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=/ \
  enable_color:=false \
  depth_module.depth_profile:=640x480x30 \
  pointcloud.enable:=true \
  pointcloud.stream_filter:=1 \
  pointcloud.allow_no_texture_points:=true
```

Key D421 adaptations:

- `enable_color:=false` — there is no RGB sensor.
- `pointcloud.stream_filter:=1` — **default is 2 (Color)**, which is why a naive
  launch produces an empty cloud on an IR-only camera. Enum: 0 Any, 1 Depth,
  2 Color, 3 Infrared, 4 Fisheye.
- `pointcloud.allow_no_texture_points:=true` — prevents points being dropped for
  lack of a colour texture.
- `camera_namespace:=/` — gives `/camera/depth/color/points`. Without it the
  default nesting produces `/camera/camera/...`. An empty value
  (`camera_namespace:=''`) is rejected as malformed.

Check the negotiated speed after any cable change:

```bash
cat /sys/bus/usb/devices/*/speed        # 5000 = USB 3, 480 = USB 2
```

---

## 9. Subscriber example

```bash
source /opt/ros/humble/setup.bash
python3 scripts/realsense_cloud_subscriber.py
```

Uses `sensor_msgs_py.point_cloud2.read_points_numpy()` for a vectorised `(N,3)`
array, filters invalid `z<=0` returns like RViz does, and prints total/valid
counts plus a z-range every 10 messages. It subscribes with
`qos_profile_sensor_data` (best effort), which is compatible with both best-effort
and reliable publishers.

Verified output:

```
msg #1 frame=camera_depth_optical_frame fields=['x', 'y', 'z'] total=31835 valid=31835
  z-range 0.59..2.93 m (mean 1.90 m)
```

---

## 10. Network access (optional — both already installed)

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml   # ws://<host>:9090 (JSON)
ros2 launch foxglove_bridge foxglove_bridge_launch.xml        # ws://<host>:8765 (binary, better for clouds)
```

Prefer Foxglove for `PointCloud2`. Both bind `0.0.0.0`; expose them only on a
trusted LAN.

Downsample at the source to cut CPU and bandwidth:

```bash
# In d421_usb2_publisher.py: -p decimation:=3  (~14k points)
# With the official wrapper:
ros2 param set /camera decimation_filter.enable true
ros2 param set /camera decimation_filter.filter_magnitude 2
```

---

## 11. Troubleshooting

| Symptom | Cause / fix |
| --- | --- |
| `ros2 topic hz` says "does not appear to be published yet" | No frames from the camera. Check `pgrep -af realsense-viewer` — only one process can own the device |
| RViz shows the grid but no points | View framing (see §7), or the display's Topic is empty |
| Cloud flickers | `Decay Time` below the ~3.5 s burst gap |
| Points look sparse | Lower `decimation`, or raise Size (m) |
| `Frame [camera_depth_optical_frame] does not exist` | Namespace mismatch — frames are un-prefixed only when the wrapper uses `camera_namespace:=/` |
| Only ~1 fps | Expected on this USB 2 link; the publisher restarts the stream every ~4 s |
| Device disappeared / re-enumerated | Marginal power or cable. `lsusb | grep 8086`, then replug |
| Camera wedged after aborted runs | Unplug/replug, or `initial_reset:=true` with the wrapper |

Hardware fixes for the underlying ~1 fps, in order of likelihood:

1. **USB-C cable rated 5 Gbps+** into a USB-C/Thunderbolt port. Many USB-C cables
   carry only USB 2 (480 Mbps) — the most common cause. This laptop (ROG Zephyrus
   G16 GU603VU) has USB 3.2 and Thunderbolt 4 ports.
2. **Powered USB hub**, which supplies full current regardless of the port.
3. Verify with `cat /sys/bus/usb/devices/*/speed` — anything other than 480 means
   USB 3 negotiated, and the official wrapper then works at 30 fps.

---

## 12. System state / reverting

During diagnosis `usbfs_memory_mb` was temporarily raised from 16 to 1024 to test a
known RealSense fix. It made no difference and was **restored to 16**:

```bash
sudo sh -c 'echo 16 > /sys/module/usbcore/parameters/usbfs_memory_mb'   # current value (16)
```

USB autosuspend was set to `on` for the camera's port during testing; it is
harmless and resets on replug. To force it back:

```bash
sudo sh -c 'echo auto > /sys/bus/usb/devices/3-1/power/control'
```

No packages were installed or removed, and no udev or GRUB changes were made. At
the end of the session the publisher and RViz2 were stopped and the camera released,
so `realsense-viewer` opens normally.
