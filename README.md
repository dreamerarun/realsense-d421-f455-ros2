# RealSense D421 and F455 point clouds in ROS 2 Humble

Two ways to get a live `PointCloud2` into RViz2, one per camera:

| | **D421** | **F455** |
| --- | --- | --- |
| Camera type | Stereo depth camera | RealSense ID face-authentication camera, no depth output |
| Where depth comes from | **Measured** by the camera | **Estimated** from the RGB image by Depth Anything V2 |
| Point cloud topic | `/camera/depth/color/points` | `/f455/points` |
| Points per cloud | ~31,800 | 56,320 |
| Measured rate | ~1.2 fps on a USB 2.0 link | ~2 Hz on an RTX 4050 Laptop GPU |
| Full guide | [D421 guide](docs/D421_ROS2_POINTCLOUD.md) | [F455 guide](docs/F455_MONOCULAR_DEPTH.md) |

> **The F455 cloud is for visualisation only.** Its distances are a guess by a
> neural network, not a measurement. Do not use it for navigation, obstacle
> avoidance or measuring.

| D421 (measured) | F455 (estimated) |
| --- | --- |
| ![D421 point cloud in RViz2](images/d421_rviz_check.png) | ![F455 estimated point cloud in RViz2](images/f455_rviz_check.png) |

## Setup

Tested on Ubuntu 22.04 with ROS 2 Humble.

```bash
git clone https://github.com/dreamerarun/realsense-d421-f455-ros2.git
cd realsense-d421-f455-ros2
source /opt/ros/humble/setup.bash
```

Python packages, using the same Python that ROS 2 uses:

```bash
pip install "numpy<2" pyrealsense2                          # D421
pip install "numpy<2" opencv-python torch transformers      # F455
```

The exact versions tested are listed in each guide. An NVIDIA GPU is recommended
for the F455; without one the node falls back to the CPU and runs slower.

## Run the D421

Close `realsense-viewer` first, because only one program can use the camera.

```bash
# Terminal 1: publish the point cloud
python3 scripts/d421_usb2_publisher.py

# Terminal 2: view it
rviz2 -d rviz/d421_cloud.rviz

# Optional: print point counts and distances
python3 scripts/realsense_cloud_subscriber.py
```

**Why a custom publisher?** On the tested USB 2.0 connection, the camera sent about
5 frames and then went silent, and the official `realsense2_camera` node received
none. This script detects the stall and restarts the stream. It is a workaround:
the likely cause is the cable or port. On a USB 3 connection, use the official node
instead ([launch command](docs/D421_ROS2_POINTCLOUD.md#8-the-official-wrapper-only-for-usb-3)).

Check your connection speed (`5000` or more is USB 3, `480` is USB 2):

```bash
cat /sys/bus/usb/devices/*/speed
```

## Run the F455

The first run downloads the Depth Anything V2 Small model (~100 MB).

```bash
# Terminal 1: capture, estimate depth, publish
python3 scripts/f455_mono_depth_publisher.py

# Terminal 2: view it
rviz2 -d rviz/f455_depth.rviz
```

If the camera is not `/dev/video0`, or the picture is sideways:

```bash
python3 scripts/f455_mono_depth_publisher.py --ros-args \
  -p device:=/dev/video2 -p rotate:=0
```

## Quick check

```bash
ros2 topic list | grep points
ros2 topic echo /camera/depth/color/points --once --field width   # D421: about 31800
ros2 topic echo /f455/points --once --field width                 # F455: 56320
```

If something goes wrong, see the troubleshooting tables for the
[D421](docs/D421_ROS2_POINTCLOUD.md#11-troubleshooting) and the
[F455](docs/F455_MONOCULAR_DEPTH.md#10-troubleshooting).

## What is in this repo

| Path | Purpose |
| --- | --- |
| `docs/D421_ROS2_POINTCLOUD.md` | D421 guide: USB 2.0 diagnosis, parameters, RViz2, official node, troubleshooting |
| `docs/F455_MONOCULAR_DEPTH.md` | F455 guide: pipeline, topics, parameters, limitations, troubleshooting |
| `scripts/d421_usb2_publisher.py` | D421 publisher with automatic stream restart |
| `scripts/f455_mono_depth_publisher.py` | F455 capture, depth estimation and publisher |
| `scripts/realsense_cloud_subscriber.py` | Example subscriber that prints point counts |
| `rviz/` | RViz2 configs for both cameras |
| `images/` | RViz2 screenshots |
