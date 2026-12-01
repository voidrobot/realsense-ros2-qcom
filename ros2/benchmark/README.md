# `realsense_benchmark`

Benchmark suite for comparing Intel RealSense RGB-D ROS 2 pipelines (Case A–D) on Qualcomm Dragonwing (Arduino VENTUNO Q, QCS8275 / Adreno 623) and ROS 2 Jazzy.

## Experiment Setup

- **Workload**: RGB (`rgb8`) + Aligned Depth (`16UC1`) + Colorized PointCloud (`xyzrgb`), `enable_sync=true`, `auto_exposure_priority=false`, IMU off.
- **Subscriber**: `realsense_benchmark::RealsenseBenchNode` (`RELIABLE`, `KeepLast(10)`, 3 `MutuallyExclusive` callback groups).
- **DDS & Backend**: FastDDS SHM (`128 MiB` segment, `32 MiB` max message); `--rs2-backend auto` uses APT `v4l2` (`2.59.1`) for `640x360@90` / `848x480@60` and workspace `rsusb` (`2.59.1`) for `1280x720@30`.
- **Timing**: `8.0 s` warmup → `30.0 s` measurement → `10.0 s` cooldown.

| Case | Camera Node | Compute | Process & Transport |
| :---: | :--- | :--- | :--- |
| **A** | Official `realsense-ros` (`4.59.1`) | CPU / NEON (`librealsense2`) | Inter-Process · `sensor_msgs` · FastDDS SHM |
| **B** | Official `realsense-ros` (`4.59.1`) | CPU / NEON (`librealsense2`) | Intra-Process · `sensor_msgs` `UniquePtr` |
| **C** | `realsense-ros` (`qirp-zerocopy`, `4.59.2`) | CPU / NEON (`librealsense2`) | Intra-Process · QIRP DMA-BUF (RGB/PC) + Aligned Depth `UniquePtr` |
| **D** | `realsense_qcom_bolt` | Adreno Vulkan 1.3 Compute | Intra-Process · QIRP DMA-BUF (RGB/PC) + Aligned Depth `UniquePtr` |

## Usage

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Full 12-case benchmark (3 profiles × Case A–D)
ros2 run realsense_benchmark run_benchmark.py

# Single-profile run (848x480@60, Case A–D)
ros2 run realsense_benchmark run_benchmark.py --quick

# Re-render table from saved JSON
ros2 run realsense_benchmark run_benchmark.py --from-json /tmp/bench_user_report.json
```

Optional live TUI (run in a second terminal; subscribes to `5 Hz` `/monitor/stream_metrics` published by `RealsenseBenchNode`):

```bash
ros2 run realsense_benchmark tui.py
```

<p align="center">
  <img src="asset/tui_demo.gif" alt="Live Telemetry TUI" width="500" />
</p>

Direct JSON runner:

```bash
ros2 run realsense_benchmark bench_unified.py \
  --profiles all --cases A,B,C,D --rs2-backend auto \
  --warmup-sec 8.0 --measure-sec 30.0 --cooldown-sec 10.0 \
  --out /tmp/bench_full_all_abcd.json
```

## Metrics

- **Freq (Hz)**: Received frame count divided by measurement duration (`30.0 s`).
- **Lat / P95 (ms)**: Mean and 95th-percentile elapsed time from `header.stamp` to subscriber callback.
- **DMA-BUF (RGB/PC)**: Percentage of RGB and PointCloud frames carrying a valid DMA-BUF file descriptor (`fd > 0`).
- **Total CPU (%)**: Combined CPU usage of publisher and subscriber processes (`100%` = 1 core).
- **CPU/Frame (ms)**: `Total CPU (%) × 10 / PointCloud Freq (Hz)`.
- **Memory RSS (MB)**: Mean combined `VmRSS` across publisher and subscriber processes.

## D455 Benchmark Results

Measured on Arduino VENTUNO Q (`Qualcomm Dragonwing QCS8275`, Ubuntu 24.04.5 LTS, kernel `6.8.0-1090-qcom`, ROS 2 Jazzy) with Intel RealSense D455 connected over USB 3.2 (`5 Gbps`). Values are 3-run means (`8.0 s` warmup, `30.0 s` measurement, `10.0 s` cooldown).

| Case | Profile | Backend | RGB Freq (Hz) | RGB Lat (ms) | Aligned Depth Freq (Hz) | Aligned Depth Lat (ms) | PointCloud Freq (Hz) | PointCloud Lat (ms) | PointCloud P95 (ms) | DMA-BUF (RGB/PC) | Total CPU (%) | CPU/Frame (ms) | Memory RSS (MB) |
| :---: | :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: | ---: | ---: | ---: |
| **A1** | `640x360@90` | `v4l2` | 89.58 | 29.6 | 85.78 | 19.0 | 85.80 | 28.1 | 35.2 | 0% | 228.9 | 26.67 | 543.5 |
| **B1** | `640x360@90` | `v4l2` | 89.84 | 17.3 | 87.28 | 14.5 | 87.28 | 17.2 | 18.8 | 0% | 108.5 | 12.43 | 273.2 |
| **C1** | `640x360@90` | `v4l2` | 89.86 | 16.9 | 87.13 | 14.2 | 87.12 | 16.8 | 18.4 | 100% | 107.7 | 12.36 | 259.4 |
| **D1** | `640x360@90` | `v4l2` | 89.84 | 15.8 | 89.84 | 16.0 | 89.84 | 16.0 | 17.2 | 100% | 44.8 | 4.98 | 267.8 |
| **A2** | `848x480@60` | `v4l2` | 56.93 | 75.8 | 56.82 | 59.0 | 56.83 | 73.9 | 110.0 | 0% | 227.1 | 39.96 | 664.4 |
| **B2** | `848x480@60` | `v4l2` | 59.66 | 27.6 | 59.24 | 23.1 | 59.26 | 27.6 | 29.5 | 0% | 105.3 | 17.77 | 296.2 |
| **C2** | `848x480@60` | `v4l2` | 59.64 | 27.7 | 59.08 | 23.2 | 59.07 | 27.6 | 29.4 | 100% | 104.5 | 17.69 | 280.3 |
| **D2** | `848x480@60` | `v4l2` | 57.76 | 24.9 | 57.76 | 25.2 | 57.76 | 25.2 | 26.9 | 100% | 35.1 | 6.08 | 271.9 |
| **A3** | `1280x720@30` | `rsusb` | 29.21 | 190.8 | 25.03 | 161.0 | 25.04 | 191.1 | 304.1 | 0% | 219.3 | 87.66 | 876.9 |
| **B3** | `1280x720@30` | `rsusb` | 30.07 | 56.0 | 29.20 | 45.0 | 29.20 | 55.3 | 57.7 | 0% | 109.8 | 37.60 | 412.1 |
| **C3** | `1280x720@30` | `rsusb` | 30.00 | 55.5 | 29.38 | 45.6 | 29.39 | 55.5 | 58.4 | 100% | 111.2 | 37.84 | 359.5 |
| **D3** | `1280x720@30` | `rsusb` | 29.63 | 49.5 | 29.63 | 50.8 | 29.63 | 50.8 | 55.2 | 100% | 41.8 | 14.10 | 322.4 |
