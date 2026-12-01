#!/usr/bin/env bash
# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0
# Install official Intel RealSense USB/IMU udev rules on the Qualcomm target board.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RULES_SRC="${REPO_ROOT}/sdk/librealsense/config/99-realsense-libusb.rules"
RULES_DST="/etc/udev/rules.d/99-realsense-libusb.rules"

if [[ ! -f "${RULES_SRC}" ]]; then
  echo "ERROR: ${RULES_SRC} not found. Run git submodule update --init first." >&2
  exit 1
fi

sudo cp "${RULES_SRC}" "${RULES_DST}"
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "Installed ${RULES_DST} and reloaded udev rules."
