# realsense-ros2-qcom

**Intel RealSense RGB-D ROS 2 stack for Qualcomm Dragonwing platforms (Arduino VENTUNO Q, QCS8275 / Adreno 623).**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square)](https://docs.ros.org/en/jazzy/)
[![Vulkan 1.3](https://img.shields.io/badge/Vulkan-1.3%20Compute-AC162C?style=flat-square)](ros2/realsense-qcom-bolt)
[![Qualcomm QIRP](https://img.shields.io/badge/Qualcomm-QIRP%20DMA--BUF-3253DC?style=flat-square)](ros2/realsense-ros)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue?style=flat-square)](LICENSE)

This repository packages two Intel RealSense ROS 2 Jazzy pipelines for Qualcomm QIRP platforms: a fork of `realsense-ros` with optional **QIRP DMA-BUF zero-copy** transport, and **`realsense_qcom_bolt`**, a static-graph **Vulkan 1.3 Compute** node that offloads RGB-D processing from the CPU to the Adreno GPU.

---

## Components

- **[`realsense-ros`](https://github.com/voidrobot/realsense-ros/tree/qirp-zerocopy)** (`realsense2_camera`): Drop-in replacement for upstream `realsense-ros` with full topic, parameter, and dynamic filter compatibility, plus optional QIRP DMA-BUF zero-copy transport (`use_qirp_transport:=true`). Use this when upstream parity or runtime filter reconfiguration is required.
- **[`realsense_qcom_bolt`](https://github.com/voidrobot/realsense-qcom-bolt)**: Static-graph RGB-D node that uses `librealsense` strictly for raw capture and runs conversion, optional filtering, depth-to-color alignment, and pointcloud deprojection in a single `VkCommandBuffer` on Vulkan 1.3 Compute with QIRP DMA-BUF zero-copy output. Use this for lower CPU utilization and end-to-end latency on fixed RGB-D workloads.

---

## Benchmark Summary (Intel RealSense D455)

Measured on **Arduino VENTUNO Q** (`QCS8275` / Adreno 623, Ubuntu 24.04.5 LTS, ROS 2 Jazzy, USB 3.2) with simultaneous **RGB (`rgb8`) + Aligned Depth (`16UC1`) + Colorized PointCloud (`xyzrgb`)** (3-run mean):

- **`640x360@90` (`v4l2`)**: `realsense_qcom_bolt` reduces combined CPU utilization from `228.9%` (upstream Inter-Process) / `108.5%` (Intra-Process) to **`44.8%`** at `89.84 Hz` and `16.0 ms` mean latency.
- **`848x480@60` (`v4l2`)**: Combined CPU utilization drops from `227.1%` / `105.3%` to **`35.1%`** at `57.76 Hz` and `25.2 ms` mean latency.
- **`1280x720@30` (`rsusb`)**: Combined CPU utilization drops from `219.3%` / `109.8%` to **`41.8%`** at `29.63 Hz` and `50.8 ms` mean latency.
- **Zero-Copy & Memory**: Both `realsense-ros` (`qirp-zerocopy`) and `realsense_qcom_bolt` achieve `100%` DMA-BUF zero-copy transport for RGB and PointCloud, reducing combined RSS from `544–877 MB` (Inter-Process) to `259–360 MB`.

For full 12-case tables, per-topic P95 latencies, and reproduction commands, see [ros2/benchmark/README.md](ros2/benchmark/README.md).

---

## Quick Start

### 1. Clone and Install udev Rules

```bash
git clone --recurse-submodules --shallow-submodules https://github.com/voidrobot/realsense-ros2-qcom.git
cd realsense-ros2-qcom
./scripts/setup_udev.sh
```

### 2. Build

Install the system ROS 2 RealSense SDK (`v4l2` backend) if not already present (`sudo apt install -y ros-jazzy-librealsense2`).

```bash
# Qualcomm QIRP (VENTUNO Q): builds local rsusb librealsense and ROS 2 packages against APT librealsense2
BUILD_WITH_QIRP=ON ./scripts/build_all.sh

# Non-Qualcomm Linux host (standard sensor_msgs)
BUILD_WITH_QIRP=OFF ./scripts/build_all.sh
```

### 3. Run

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Option 1: realsense_qcom_bolt (Vulkan 1.3 Compute + QIRP DMA-BUF)
ros2 launch realsense_qcom_bolt bolt.launch.py

# Option 2: realsense2_camera (upstream-compatible wrapper + QIRP DMA-BUF)
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true pointcloud.enable:=true use_qirp_transport:=true

# Optional: run benchmark suite (open tui.py in a second terminal for live metrics)
ros2 run realsense_benchmark run_benchmark.py --quick
```

To use the `rsusb` backend instead of `v4l2` (recommended for `1280x720@30` on VENTUNO Q to avoid `uvcvideo` depth frame drops):

```bash
export LD_LIBRARY_PATH="$(pwd)/install/librealsense-rsusb/lib:${LD_LIBRARY_PATH:-}"
```

---

## License

Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE). Individual submodules retain their respective upstream licenses and notices.
