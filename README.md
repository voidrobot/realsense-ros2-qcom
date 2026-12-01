# `realsense-ros2-qcom`

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square)](https://docs.ros.org/en/jazzy/)
[![Vulkan 1.3](https://img.shields.io/badge/Vulkan-1.3%20Compute-AC162C?style=flat-square)](ros2/realsense-qcom-bolt)
[![Qualcomm QIRP](https://img.shields.io/badge/Qualcomm-QIRP%20DMA--BUF-3253DC?style=flat-square)](ros2/realsense-ros)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue?style=flat-square)](LICENSE)

Intel RealSense RGB-D ROS 2 Jazzy stack optimized for Qualcomm Dragonwing platforms (Arduino VENTUNO Q, QCS8275 / Adreno 623).

Official `librealsense` and `realsense-ros` already provide a mature RGB-D pipeline for ROS 2. This repository extends them in two ways: it adds **Qualcomm QIRP DMA-BUF Zero-Copy** transport to `realsense-ros` for lower memory usage and direct downstream handoff, and includes **`realsense_qcom_bolt`**, a dedicated **Vulkan 1.3 Compute** node that further reduces CPU utilization and end-to-end latency.

---

## Components

| Path | Package | Role |
| :--- | :--- | :--- |
| `sdk/librealsense` | `librealsense2` | Official upstream C++ SDK (`v2.59.1`, ARM64 NEON, local `rsusb` build matching APT `v4l2`) |
| `ros2/realsense-ros` | `realsense2_camera` | Drop-in ROS 2 wrapper with optional QIRP DMA-BUF Zero-Copy |
| `ros2/realsense-qcom-bolt` | `realsense_qcom_bolt` | Static-graph Vulkan 1.3 Compute RGB-D node + QIRP DMA-BUF Zero-Copy ([README](ros2/realsense-qcom-bolt/README.md)) |
| `ros2/benchmark` | `realsense_benchmark` | Controlled 4-way benchmark suite and live telemetry TUI ([README](ros2/benchmark/README.md)) |

> **Note on `sdk/librealsense`**: Standard `v4l2` streaming uses the system APT package (`ros-jazzy-librealsense2`, `v2.59.1`). On Arduino VENTUNO Q, the onboard TI `TUSB73x0` xHCI controller drops `1280x720` Depth (`Z16`) frames under the Linux kernel `uvcvideo` (V4L2) driver. Pinning official upstream `librealsense` (`v2.59.1`) lets `scripts/build_all.sh` build a matching-ABI `rsusb` (`libusb`, `FORCE_RSUSB_BACKEND=ON`) prefix locally (`install/librealsense-rsusb`), avoiding `uvcvideo` drops at high resolutions without modifying the system SDK.

### Choosing a Pipeline

- **`realsense2_camera`**: Drop-in compatibility with official `realsense-ros` topics, parameters, and dynamic filters, plus optional QIRP DMA-BUF Zero-Copy (`use_qirp_transport:=true`).
- **`realsense_qcom_bolt`**: Static-graph RGB-D node (RGB + Aligned Depth + PointCloud) offloaded to Adreno Vulkan 1.3 Compute for minimum CPU load and latency.

---

## Benchmark Highlights (Intel RealSense D455)

Measured on **Arduino VENTUNO Q** (`QCS8275` / Adreno 623, Ubuntu 24.04.5 LTS, ROS 2 Jazzy, USB 3.2) running simultaneous **RGB + Aligned Depth + Colorized PointCloud** (3-run mean):

- **`640x360@90` (`v4l2`)**: `realsense_qcom_bolt` cuts Total CPU from `228.9%` (official Inter-Process) / `108.5%` (Intra-Process) down to **`44.8%`** at `89.84 Hz` and `16.0 ms` latency.
- **`848x480@60` (`v4l2`)**: Total CPU drops from `227.1%` / `105.3%` down to **`35.1%`** at `57.76 Hz` and `25.2 ms` latency.
- **`1280x720@30` (`rsusb`)**: Total CPU drops from `219.3%` / `109.8%` down to **`41.8%`** at `29.63 Hz` and `50.8 ms` latency.
- **Zero-Copy & Memory**: Both `realsense-ros` (`qirp-zerocopy`) and `realsense_qcom_bolt` deliver `100%` zero-copy DMA-BUF transport for RGB and PointCloud, reducing RSS from `544–877 MB` (Inter-Process) to `259–360 MB`.

For full 12-case tables, per-topic latencies (P95), and reproduction commands, see [ros2/benchmark/README.md](ros2/benchmark/README.md).

---

## Quick Start

### 1. Clone and Install udev Rules

```bash
git clone --recurse-submodules --shallow-submodules https://github.com/voidrobot/realsense-ros2-qcom.git
cd realsense-ros2-qcom
./scripts/setup_udev.sh
```

### 2. Build

Install the system ROS 2 RealSense SDK (`v4l2` backend) first if not already present (`sudo apt install -y ros-jazzy-librealsense2`).

```bash
# Qualcomm QIRP (VENTUNO Q): builds sdk/librealsense (rsusb) and ROS 2 packages against APT librealsense2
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

# Option 2: realsense2_camera (drop-in wrapper + QIRP DMA-BUF)
ros2 launch realsense2_camera rs_launch.py \
  align_depth.enable:=true pointcloud.enable:=true use_qirp_transport:=true

# Optional: run benchmark suite (open tui.py in a second terminal for live metrics)
ros2 run realsense_benchmark run_benchmark.py --quick
```

To use the `rsusb` backend instead of `v4l2` (recommended for `1280x720@30` on VENTUNO Q):

```bash
export LD_LIBRARY_PATH="$(pwd)/install/librealsense-rsusb/lib:${LD_LIBRARY_PATH:-}"
```

---

## License

Apache-2.0. See [LICENSE](LICENSE) and [NOTICE](NOTICE). Individual submodules retain their respective upstream licenses and notices.
