# realsense-ros2-qcom

**Intel RealSense RGB-D ROS 2 stack for Qualcomm Dragonwing platforms (Arduino VENTUNO Q, QCS8275 / Adreno 623).**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square)](https://docs.ros.org/en/jazzy/)
[![Vulkan 1.3](https://img.shields.io/badge/Vulkan-1.3%20Compute-AC162C?style=flat-square)](ros2/realsense-qcom-bolt)
[![Qualcomm QIRP](https://img.shields.io/badge/Qualcomm-QIRP%20DMA--BUF-3253DC?style=flat-square)](ros2/realsense-ros)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue?style=flat-square)](LICENSE)

Upstream `realsense-ros` lacks Qualcomm **QIRP DMA-BUF zero-copy** support and runs RGB-D processing on the CPU. This repository addresses both limitations on Qualcomm Dragonwing platforms with a QIRP-enabled fork of `realsense-ros`, a standalone **Vulkan 1.3 Compute** alternative (`realsense_qcom_bolt`), and a comparative benchmark suite against the upstream stack.

---

## Demo

<p align="center">
  <a href="https://youtu.be/ywqa3eeCz9U">
    <img src="https://img.youtube.com/vi/ywqa3eeCz9U/maxresdefault.jpg" alt="ROS 2 RealSense D455 Demo: Official realsense-ros vs realsense-qcom-bolt" width="800" />
  </a>
</p>

Live side-by-side comparison of official `realsense-ros` (Inter-Process SHM) vs. `realsense_qcom_bolt` (Vulkan 1.3 Compute + QIRP DMA-BUF Zero-Copy) at `848x480@60` (`v4l2`) and `1280x720@30` (`rsusb`) on Arduino VENTUNO Q (`QCS8275`). *(Click the thumbnail to watch on YouTube; CPU figures in the video include live 30 Hz remote RViz2 `--preview` publishing.)*

---

## Components

- **[`realsense-ros`](https://github.com/voidrobot/realsense-ros/tree/qirp-zerocopy)**: Fork of upstream `realsense2_camera` adding optional **QIRP DMA-BUF zero-copy** transport (`use_qirp_transport:=true`). Achieves `100%` DMA-BUF `fd` handoff for RGB and PointCloud with lower resident memory (RSS) than upstream.
- **[`realsense_qcom_bolt`](https://github.com/voidrobot/realsense-qcom-bolt)**: Standalone **Vulkan 1.3 Compute** alternative to `realsense-ros` that offloads CPU-bound RGB-D stages (conversion, filtering, alignment, deprojection) to the GPU with QIRP DMA-BUF zero-copy output. Reduces combined CPU utilization to `35–45%` (vs. `105–111%` upstream intra-process and `219–229%` inter-process) across `640x360@90`, `848x480@60`, and `1280x720@30` on Intel RealSense D455.
- **[`realsense_benchmark`](ros2/benchmark/README.md)**: Controlled benchmark suite comparing upstream (inter-/intra-process), QIRP, and Vulkan pipelines (full 12-case tables, per-topic P95 latencies, live TUI) on Arduino VENTUNO Q (`QCS8275` / Adreno 623).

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
