#!/usr/bin/env bash
# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0
# One-stop workspace build script (local install/, no global system installation):
#   - V4L2 backend: uses system APT ros-jazzy-librealsense2 (no duplicate local V4L2 build)
#   1. sdk/librealsense RSUSB prefix (upstream NEON, libusb -> install/librealsense-rsusb, optional)
#   2. ros2/ packages (realsense2_camera, realsense_qcom_bolt, realsense_benchmark) linked against APT librealsense2
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_WITH_QIRP="${BUILD_WITH_QIRP:-ON}"
BUILD_RSUSB="${BUILD_RSUSB:-ON}"
BUILD_JOBS="${BUILD_JOBS:-$(nproc)}"

LRS_RSUSB_PREFIX="${REPO_ROOT}/install/librealsense-rsusb"

set +u
source /opt/ros/jazzy/setup.bash
set -u

extract_rs2_version() {
  local header="$1"
  local maj min pat
  maj="$(awk '/^#define[[:space:]]+RS2_API_MAJOR_VERSION[[:space:]]+/ {print $3; exit}' "${header}")"
  min="$(awk '/^#define[[:space:]]+RS2_API_MINOR_VERSION[[:space:]]+/ {print $3; exit}' "${header}")"
  pat="$(awk '/^#define[[:space:]]+RS2_API_PATCH_VERSION[[:space:]]+/ {print $3; exit}' "${header}")"
  echo "${maj}.${min}.${pat}"
}

SYS_RS_HEADER=""
for candidate in /opt/ros/jazzy/include/librealsense2/rs.h /usr/include/librealsense2/rs.h; do
  if [[ -f "${candidate}" ]]; then
    SYS_RS_HEADER="${candidate}"
    break
  fi
done

if [[ -z "${SYS_RS_HEADER}" ]]; then
  echo "ERROR: System librealsense2 headers not found. Install 'ros-jazzy-librealsense2' first:" >&2
  echo "  sudo apt update && sudo apt install -y ros-jazzy-librealsense2" >&2
  exit 1
fi

SYS_RS_VER="$(extract_rs2_version "${SYS_RS_HEADER}")"
SYS_RS_MM="${SYS_RS_VER%.*}"
echo "Detected system APT librealsense2 (V4L2): v${SYS_RS_VER} (${SYS_RS_HEADER})"

if [[ "${BUILD_RSUSB}" == "ON" ]]; then
  SDK_RS_HEADER="${REPO_ROOT}/sdk/librealsense/include/librealsense2/rs.h"
  if [[ ! -f "${SDK_RS_HEADER}" ]]; then
    echo "ERROR: sdk/librealsense submodule is not initialized. Run: git submodule update --init --recursive" >&2
    exit 1
  fi
  SDK_RS_VER="$(extract_rs2_version "${SDK_RS_HEADER}")"
  SDK_RS_MM="${SDK_RS_VER%.*}"
  if [[ "${SYS_RS_MM}" != "${SDK_RS_MM}" ]]; then
    echo "ERROR: ABI/SONAME mismatch between system APT librealsense2 (v${SYS_RS_VER}) and sdk/librealsense (v${SDK_RS_VER})." >&2
    echo "       Checkout matching tag in sdk/librealsense so LD_LIBRARY_PATH RSUSB swap stays ABI-compatible." >&2
    exit 1
  fi
  if [[ "${SYS_RS_VER}" != "${SDK_RS_VER}" ]]; then
    echo "WARNING: Patch version differs (APT v${SYS_RS_VER} vs sdk/librealsense v${SDK_RS_VER}); SONAME v${SYS_RS_MM} matches." >&2
  fi

  echo "=== [1/2] Building sdk/librealsense v${SDK_RS_VER} (NEON, RSUSB -> ${LRS_RSUSB_PREFIX}) ==="
  cmake -S "${REPO_ROOT}/sdk/librealsense" -B "${REPO_ROOT}/build/librealsense-rsusb" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${LRS_RSUSB_PREFIX}" \
    -DFORCE_RSUSB_BACKEND=ON \
    -DBUILD_WITH_NEON=ON \
    -DBUILD_EXAMPLES=OFF \
    -DBUILD_GRAPHICAL_EXAMPLES=OFF \
    -DBUILD_TOOLS=OFF \
    -DBUILD_GLSL_EXTENSIONS=OFF \
    -DCHECK_FOR_UPDATES=OFF \
    -DENABLE_AI_ASSISTANT=OFF \
    -DBUILD_UNIT_TESTS=OFF
  cmake --build "${REPO_ROOT}/build/librealsense-rsusb" -j"${BUILD_JOBS}"
  cmake --install "${REPO_ROOT}/build/librealsense-rsusb"
else
  echo "=== [1/2] Skipping RSUSB build (BUILD_RSUSB=${BUILD_RSUSB}) ==="
fi

echo "=== [2/2] Building ROS 2 packages under ros2/ (QIRP=${BUILD_WITH_QIRP}, APT librealsense2 v${SYS_RS_VER}) ==="
cd "${REPO_ROOT}"
colcon build \
  --symlink-install \
  --base-paths ros2 \
  --packages-ignore realsense2_camera_msgs \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DBUILD_WITH_QIRP="${BUILD_WITH_QIRP}" \
    -DBUILD_TESTING=OFF

echo "=== BUILD COMPLETE ==="
echo "Run (default V4L2 via system APT librealsense2 v${SYS_RS_VER}):"
echo "  source /opt/ros/jazzy/setup.bash"
echo "  source ${REPO_ROOT}/install/setup.bash"
if [[ "${BUILD_RSUSB}" == "ON" ]]; then
  echo "Run (RSUSB override, e.g. 1280x720@30 on VENTUNO Q):"
  echo "  export LD_LIBRARY_PATH=${LRS_RSUSB_PREFIX}/lib:\${LD_LIBRARY_PATH:-}"
fi
