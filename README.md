# realsense-ros2-qcom

**Intel RealSense RGB-D ROS 2 stack for Qualcomm Dragonwing platforms (Arduino VENTUNO Q, QCS8275 / Adreno 623).**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?style=flat-square)](https://docs.ros.org/en/jazzy/)
[![Vulkan 1.3](https://img.shields.io/badge/Vulkan-1.3%20Compute-AC162C?style=flat-square)](ros2/realsense-qcom-bolt)
[![Qualcomm QIRP](https://img.shields.io/badge/Qualcomm-QIRP%20DMA--BUF-3253DC?style=flat-square)](ros2/realsense-ros)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue?style=flat-square)](LICENSE)

This repository packages two Intel RealSense ROS 2 Jazzy pipelines for Qualcomm QIRP platforms: a fork of `realsense-ros` with optional **QIRP DMA-BUF zero-copy** transport, and **`realsense_qcom_bolt`**, a static-graph **Vulkan 1.3 Compute** node that offloads RGB-D processing from the CPU to the Adreno GPU.

---

## Components

- **[`realsense-ros`](https://github.com/voidrobot/realsense-ros/tree/qirp-zerocopy)**: Fork of upstream `realsense2_camera` adding optional **QIRP DMA-BUF zero-copy** transport (`use_qirp_transport:=true`).
- **[`realsense_qcom_bolt`](https://github.com/voidrobot/realsense-qcom-bolt)**: Dedicated **Vulkan 1.3 Compute** RGB-D node with QIRP DMA-BUF zero-copy for lower CPU utilization and latency (see [package README](https://github.com/voidrobot/realsense-qcom-bolt) for architecture and parameters).

---

## Benchmark Summary

Measured on **Arduino VENTUNO Q** (`QCS8275` / Adreno 623, Ubuntu 24.04.5 LTS, ROS 2 Jazzy) with an **Intel RealSense D455** (USB 3.2) running simultaneous **RGB (`rgb8`) + Aligned Depth (`16UC1`) + Colorized PointCloud (`xyzrgb`)** (3-run mean, intra-process):

| Profile | Stack | PointCloud (Hz / ms) | DMA-BUF (RGB/PC) | Total CPU (%) | RSS (MB) |
| :--- | :--- | :---: | :---: | ---: | ---: |
| `640x360@90` (`v4l2`) | Upstream `realsense-ros` | 87.28 / 17.2 | 0% | 108.5 | 273.2 |
| | `realsense-ros` (`qirp-zerocopy`) | 87.12 / 16.8 | 100% | 107.7 | 259.4 |
| | **`realsense_qcom_bolt`** | **89.84 / 16.0** | **100%** | **44.8** | **267.8** |
| `848x480@60` (`v4l2`) | Upstream `realsense-ros` | 59.26 / 27.6 | 0% | 105.3 | 296.2 |
| | `realsense-ros` (`qirp-zerocopy`) | 59.07 / 27.6 | 100% | 104.5 | 280.3 |
| | **`realsense_qcom_bolt`** | **57.76 / 25.2** | **100%** | **35.1** | **271.9** |
| `1280x720@30` (`rsusb`) | Upstream `realsense-ros` | 29.20 / 55.3 | 0% | 109.8 | 412.1 |
| | `realsense-ros` (`qirp-zerocopy`) | 29.39 / 55.5 | 100% | 111.2 | 359.5 |
| | **`realsense_qcom_bolt`** | **29.63 / 50.8** | **100%** | **41.8** | **322.4** |

Inter-process upstream baseline (`219–229%` CPU, `544–877 MB` RSS), per-topic P95 latencies, and reproduction commands are in [ros2/benchmark/README.md](ros2/benchmark/README.md).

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
