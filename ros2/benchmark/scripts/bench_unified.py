#!/usr/bin/env python3
# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0
"""Unified 4-way RealSense ROS 2 benchmark runner (Case A / B / C / D).

Controls FastDDS SHM (128 MiB segment / 32 MiB maxMessageSize), C++ subscriber
(RELIABLE + KeepLast(10)), librealsense2 backend selection (v4l2 / rsusb), and
camera exposure priority across 4 stacks:
  Case A: Upstream realsense-ros (4.59.1) + Inter-Process (FastDDS SHM)
  Case B: Upstream realsense-ros (4.59.1) + Intra-Process (ROS 2 UniquePtr)
  Case C: Workspace realsense-ros (4.59.2) + Intra-Process (QIRP DMA-BUF Zero-Copy)
  Case D: Workspace realsense-qcom-bolt (Vulkan 1.3 / bypass) + Intra-Process (QIRP Zero-Copy)
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple


def _resolve_package_paths() -> Tuple[Path, Path, Path]:
    """Resolve install root, SHM XML, and bench executable via ament_index with fallback."""
    try:
        from ament_index_python.packages import (
            get_package_prefix,
            get_package_share_directory,
        )

        pkg_prefix = Path(get_package_prefix("realsense_benchmark"))
        pkg_share = Path(get_package_share_directory("realsense_benchmark"))
        install_root = pkg_prefix.parent
        shm_xml = pkg_share / "config/fastdds_shm_large.xml"
        bench_exec = pkg_prefix / "lib/realsense_benchmark/realsense_bench_node"
        if shm_xml.is_file() and bench_exec.is_file():
            return install_root, shm_xml, bench_exec
    except Exception:
        pass

    ws_root = Path(__file__).resolve().parents[3]
    install_root = ws_root / "install"
    shm_xml = ws_root / "ros2/benchmark/config/fastdds_shm_large.xml"
    bench_exec = install_root / "realsense_benchmark/lib/realsense_benchmark/realsense_bench_node"
    return install_root, shm_xml, bench_exec


INSTALL_ROOT, SHM_XML, BENCH_EXEC = _resolve_package_paths()
APT_CAMERA_EXEC = Path("/opt/ros/jazzy/lib/realsense2_camera/realsense2_camera_node")
EXCLUDE_LEGACY_MARKERS = ("/install/librealsense", "/install/realsense2_camera")
CLK_TCK = os.sysconf("SC_CLK_TCK")
INTEL_USB_VID = "8086"

ALL_PROFILES: List[Tuple[str, str, str]] = [
    ("1", "640x360@90", "640x360x90"),
    ("2", "848x480@60", "848x480x60"),
    ("3", "1280x720@30", "1280x720x30"),
]


@dataclass
class ProcSample:
    cpu_samples: List[float] = field(default_factory=list)
    rss_samples: List[float] = field(default_factory=list)


def read_proc_ticks(pid: int) -> Optional[int]:
    try:
        with open(f"/proc/{pid}/stat", "r", encoding="utf-8") as f:
            content = f.read()
        fields = content.rsplit(")", 1)[1].split()
        return int(fields[11]) + int(fields[12])
    except (FileNotFoundError, ProcessLookupError, IndexError, ValueError):
        return None


def read_proc_rss_mb(pid: int) -> Optional[float]:
    try:
        with open(f"/proc/{pid}/status", "r", encoding="utf-8") as f:
            for line in f:
                if line.startswith("VmRSS:"):
                    return int(line.split()[1]) / 1024.0
    except (FileNotFoundError, ProcessLookupError, IndexError, ValueError):
        return None
    return None


def find_pid_in_pgid(pgid: int, comm_prefix: str) -> Optional[int]:
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            if os.getpgid(pid) != pgid:
                continue
            with open(f"/proc/{pid}/comm", "r", encoding="utf-8") as f:
                comm = f.read().strip()
            if comm.startswith(comm_prefix):
                return pid
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    return None


def kill_process_group(proc: Optional[subprocess.Popen]) -> None:
    if proc is None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except ProcessLookupError:
        return
    try:
        os.killpg(pgid, signal.SIGINT)
    except ProcessLookupError:
        return
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return
        time.sleep(0.1)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=2.0)
    except subprocess.TimeoutExpired:
        pass


def build_legacy_env(backend: str = "apt") -> Dict[str, str]:
    """Strip workspace realsense2_camera; inject librealsense-rsusb only when backend == 'rsusb'."""
    env = dict(os.environ)
    for var in ("LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH"):
        val = env.get(var, "")
        if not val:
            continue
        filtered = [
            p for p in val.split(os.pathsep)
            if p and not any(m in p for m in EXCLUDE_LEGACY_MARKERS)
        ]
        env[var] = os.pathsep.join(filtered)
    if backend == "rsusb":
        rsusb_lib = str(INSTALL_ROOT / "librealsense-rsusb/lib")
        cur_ld = env.get("LD_LIBRARY_PATH", "")
        env["LD_LIBRARY_PATH"] = f"{rsusb_lib}{os.pathsep}{cur_ld}" if cur_ld else rsusb_lib
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(SHM_XML)
    env["FASTDDS_DEFAULT_PROFILES_FILE"] = str(SHM_XML)
    env.pop("RS2_BACKEND", None)
    return env


def build_workspace_env(backend: Optional[str] = None) -> Dict[str, str]:
    """Configure LD_LIBRARY_PATH for workspace nodes (apt/v4l2 via system APT, or rsusb via workspace)."""
    env = dict(os.environ)
    sel = (backend if backend is not None else env.get("RS2_BACKEND", "apt")).strip().lower()
    v4l2_lib = str(INSTALL_ROOT / "librealsense/lib")
    rsusb_lib = str(INSTALL_ROOT / "librealsense-rsusb/lib")
    ld = env.get("LD_LIBRARY_PATH", "")
    parts = [p for p in ld.split(os.pathsep) if p and p not in (v4l2_lib, rsusb_lib)]
    if sel == "rsusb":
        env["LD_LIBRARY_PATH"] = os.pathsep.join([rsusb_lib] + parts)
    else:
        env["LD_LIBRARY_PATH"] = os.pathsep.join(parts)
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(SHM_XML)
    env["FASTDDS_DEFAULT_PROFILES_FILE"] = str(SHM_XML)
    return env


def verify_usb3() -> str:
    """Deterministically verify an Intel RealSense (VID 8086) device is linked at >= 5000 Mbps via sysfs."""
    usb_root = Path("/sys/bus/usb/devices")
    found_devices: List[str] = []
    if usb_root.is_dir():
        for dev in sorted(usb_root.iterdir()):
            vid_file = dev / "idVendor"
            speed_file = dev / "speed"
            if not (vid_file.is_file() and speed_file.is_file()):
                continue
            try:
                vid = vid_file.read_text(encoding="utf-8").strip().lower()
                if vid != INTEL_USB_VID:
                    continue
                pid = (dev / "idProduct").read_text(encoding="utf-8").strip().lower() if (dev / "idProduct").is_file() else "?"
                speed = float(speed_file.read_text(encoding="utf-8").strip())
                found_devices.append(f"{dev.name} (VID:PID={vid}:{pid}, speed={speed:.0f}M)")
                if speed >= 5000.0:
                    return found_devices[-1]
            except (OSError, ValueError):
                continue

    if found_devices:
        raise RuntimeError(
            "Intel RealSense detected but NOT linked at USB 3.2 (>=5000M): "
            + ", ".join(found_devices)
        )
    raise RuntimeError("No Intel RealSense USB device (VID 8086) detected under /sys/bus/usb/devices")


def verify_log_markers(log_path: Path, required_markers: List[str], case_id: str) -> None:
    if not required_markers:
        return
    text = log_path.read_text(encoding="utf-8", errors="replace")
    for marker in required_markers:
        if marker not in text:
            raise RuntimeError(
                f"Case {case_id} version/isolation check failed: missing '{marker}' in {log_path}"
            )


def summarize_samples(s: ProcSample) -> Dict[str, float]:
    cpu_avg = sum(s.cpu_samples) / len(s.cpu_samples) if s.cpu_samples else 0.0
    cpu_max = max(s.cpu_samples) if s.cpu_samples else 0.0
    rss_avg = sum(s.rss_samples) / len(s.rss_samples) if s.rss_samples else 0.0
    return {
        "cpu_avg_pct": round(cpu_avg, 2),
        "cpu_max_pct": round(cpu_max, 2),
        "rss_avg_mb": round(rss_avg, 2),
        "sample_count": len(s.cpu_samples),
    }


def _short_topic_label(topic_name: str) -> str:
    if topic_name.endswith("/color/image_raw"):
        return "color"
    if topic_name.endswith("/aligned_depth_to_color/image_raw"):
        return "aligned_depth"
    if topic_name.endswith("/points"):
        return "pointcloud"
    if topic_name.endswith("/infra1/image_rect_raw"):
        return "infra1"
    if topic_name.endswith("/infra2/image_rect_raw"):
        return "infra2"
    return topic_name.rsplit("/", 1)[-1]


def _build_external_pub_cmd(
    camera_exec: Path, rs_profile: str, use_neon_param: bool, stream_mode: str
) -> List[str]:
    pc_prefix = "pointcloud__neon_" if use_neon_param else "pointcloud"
    base = [
        str(camera_exec),
        "--ros-args",
        "-r", "__ns:=/camera",
        "-r", "__node:=camera",
        "-p", "enable_gyro:=false",
        "-p", "enable_accel:=false",
    ]
    if stream_mode == "color":
        return base + [
            "-p", "enable_color:=true",
            "-p", "enable_depth:=false",
            "-p", "enable_infra1:=false",
            "-p", "enable_infra2:=false",
            "-p", "enable_sync:=false",
            "-p", f"rgb_camera.color_profile:={rs_profile}",
            "-p", "rgb_camera.enable_auto_exposure:=false",
            "-p", "rgb_camera.exposure:=85",
            "-p", "rgb_camera.auto_exposure_priority:=false",
            "-p", "align_depth.enable:=false",
            "-p", f"{pc_prefix}.enable:=false",
        ]
    if stream_mode == "ir_stereo":
        return base + [
            "-p", "enable_color:=false",
            "-p", "enable_depth:=false",
            "-p", "enable_infra1:=true",
            "-p", "enable_infra2:=true",
            "-p", "enable_sync:=false",
            "-p", f"depth_module.infra_profile:={rs_profile}",
            "-p", "depth_module.enable_auto_exposure:=false",
            "-p", "depth_module.exposure:=8500",
            "-p", "align_depth.enable:=false",
            "-p", f"{pc_prefix}.enable:=false",
        ]
    return base + [
        "-p", "enable_color:=true",
        "-p", "enable_depth:=true",
        "-p", "enable_sync:=true",
        "-p", f"rgb_camera.color_profile:={rs_profile}",
        "-p", "rgb_camera.enable_auto_exposure:=false",
        "-p", "rgb_camera.exposure:=85",
        "-p", "rgb_camera.auto_exposure_priority:=false",
        "-p", f"depth_module.depth_profile:={rs_profile}",
        "-p", "depth_module.enable_auto_exposure:=false",
        "-p", "depth_module.exposure:=8500",
        "-p", "align_depth.enable:=true",
        "-p", f"{pc_prefix}.enable:=true",
        "-p", f"{pc_prefix}.stream_filter:=2",
    ]


def run_external_case(
    case_id: str,
    stack_name: str,
    profile_label: str,
    rs_profile: str,
    camera_exec: Path,
    camera_env: Dict[str, str],
    use_neon_param: bool,
    required_markers: List[str],
    warmup_sec: float,
    measure_sec: float,
    timeout_sec: float,
    stream_mode: str = "rgbd",
    enable_preview: bool = False,
) -> Dict:
    out_json = Path(f"/tmp/bench_unified_{case_id}.json")
    if out_json.exists():
        out_json.unlink()

    pub_cmd = _build_external_pub_cmd(camera_exec, rs_profile, use_neon_param, stream_mode)
    sub_cmd = [
        str(BENCH_EXEC),
        "--ros-args",
        "-p", f"stream_mode:={stream_mode}",
        "-p", "use_standard_msgs:=true",
        "-p", f"warmup_sec:={warmup_sec}",
        "-p", f"measure_sec:={measure_sec}",
        "-p", f"out_json:={out_json}",
        "-p", "color_topic:=/camera/camera/color/image_raw",
        "-p", "aligned_depth_topic:=/camera/camera/aligned_depth_to_color/image_raw",
        "-p", "pointcloud_topic:=/camera/camera/depth/color/points",
        "-p", "infra1_topic:=/camera/camera/infra1/image_rect_raw",
        "-p", "infra2_topic:=/camera/camera/infra2/image_rect_raw",
        "-p", f"enable_preview:={'true' if enable_preview else 'false'}",
    ]

    pub_log_path = Path(f"/tmp/bench_unified_{case_id}_pub.log")
    sub_log_path = Path(f"/tmp/bench_unified_{case_id}_sub.log")
    pub_m, sub_m, tot_m = ProcSample(), ProcSample(), ProcSample()
    pub_exit_err: Optional[str] = None
    pub_proc = sub_proc = None

    with open(pub_log_path, "w", encoding="utf-8") as log_pub, open(sub_log_path, "w", encoding="utf-8") as log_sub:
        try:
            pub_proc = subprocess.Popen(
                pub_cmd, env=camera_env, stdout=log_pub, stderr=subprocess.STDOUT, preexec_fn=os.setsid
            )
            time.sleep(1.5)
            sub_proc = subprocess.Popen(
                sub_cmd, env=build_workspace_env("apt"), stdout=log_sub, stderr=subprocess.STDOUT, preexec_fn=os.setsid
            )

            t0 = prev_t = time.monotonic()
            prev_pub_ticks = read_proc_ticks(pub_proc.pid)
            prev_sub_ticks = read_proc_ticks(sub_proc.pid)

            while time.monotonic() - t0 < timeout_sec:
                time.sleep(1.0)
                now = time.monotonic()
                dt = now - prev_t
                elapsed = now - t0

                if out_json.exists() and out_json.stat().st_size > 0:
                    time.sleep(0.3)
                    break

                pub_rc = pub_proc.poll()
                if pub_rc is not None:
                    pub_exit_err = (
                        f"Case {case_id} publisher exited prematurely (rc={pub_rc}) "
                        f"at t={elapsed:.1f}s; see {pub_log_path}"
                    )
                    break

                sub_rc = sub_proc.poll()
                if sub_rc is not None and not (out_json.exists() and out_json.stat().st_size > 0):
                    pub_exit_err = (
                        f"Case {case_id} subscriber exited prematurely (rc={sub_rc}) "
                        f"at t={elapsed:.1f}s; see {sub_log_path}"
                    )
                    break

                cur_pub_ticks = read_proc_ticks(pub_proc.pid)
                cur_sub_ticks = read_proc_ticks(sub_proc.pid)

                if elapsed >= warmup_sec and dt > 0.1:
                    p_cpu = ((cur_pub_ticks - prev_pub_ticks) / CLK_TCK) / dt * 100.0 if (prev_pub_ticks is not None and cur_pub_ticks is not None) else 0.0
                    s_cpu = ((cur_sub_ticks - prev_sub_ticks) / CLK_TCK) / dt * 100.0 if (prev_sub_ticks is not None and cur_sub_ticks is not None) else 0.0
                    p_rss = read_proc_rss_mb(pub_proc.pid) or 0.0
                    s_rss = read_proc_rss_mb(sub_proc.pid) or 0.0
                    pub_m.cpu_samples.append(p_cpu)
                    pub_m.rss_samples.append(p_rss)
                    sub_m.cpu_samples.append(s_cpu)
                    sub_m.rss_samples.append(s_rss)
                    tot_m.cpu_samples.append(p_cpu + s_cpu)
                    tot_m.rss_samples.append(p_rss + s_rss)

                prev_t = now
                prev_pub_ticks = cur_pub_ticks
                prev_sub_ticks = cur_sub_ticks

                if out_json.exists() and out_json.stat().st_size > 0:
                    time.sleep(0.3)
                    break
        finally:
            kill_process_group(sub_proc)
            kill_process_group(pub_proc)

    if pub_exit_err is not None:
        raise RuntimeError(pub_exit_err)
    if not out_json.exists() or out_json.stat().st_size == 0:
        raise RuntimeError(f"Case {case_id} failed to produce {out_json}")
    verify_log_markers(pub_log_path, required_markers, case_id)

    data = json.loads(out_json.read_text(encoding="utf-8"))
    return {
        "case_id": case_id,
        "stack": stack_name,
        "profile": profile_label,
        "transport": "FastDDS SHM (inter-process, C++ standard_msgs)",
        "bench": data,
        "pub_proc": summarize_samples(pub_m),
        "sub_proc": summarize_samples(sub_m),
        "total_proc": summarize_samples(tot_m),
    }


def run_container_case(
    case_id: str,
    stack_name: str,
    profile_label: str,
    transport_desc: str,
    launch_cmd: List[str],
    proc_env: Dict[str, str],
    required_markers: List[str],
    warmup_sec: float,
    measure_sec: float,
    timeout_sec: float,
) -> Dict:
    out_json = Path(f"/tmp/bench_unified_{case_id}.json")
    if out_json.exists():
        out_json.unlink()

    log_path = Path(f"/tmp/bench_unified_{case_id}.log")
    tot_m = ProcSample()
    proc_exit_err: Optional[str] = None
    proc = None

    with open(log_path, "w", encoding="utf-8") as log_f:
        try:
            proc = subprocess.Popen(
                launch_cmd,
                env=proc_env,
                stdout=log_f,
                stderr=subprocess.STDOUT,
                preexec_fn=os.setsid,
            )
            pgid = os.getpgid(proc.pid)
            t0 = prev_t = time.monotonic()
            container_pid = None
            prev_ticks = None

            while time.monotonic() - t0 < timeout_sec:
                time.sleep(1.0)
                now = time.monotonic()
                dt = now - prev_t
                elapsed = now - t0

                if out_json.exists() and out_json.stat().st_size > 0:
                    time.sleep(0.3)
                    break

                rc = proc.poll()
                if rc is not None:
                    proc_exit_err = (
                        f"Case {case_id} container launch exited prematurely (rc={rc}) "
                        f"at t={elapsed:.1f}s; see {log_path}"
                    )
                    break

                if container_pid is None:
                    container_pid = find_pid_in_pgid(pgid, "component_conta")

                cur_ticks = read_proc_ticks(container_pid) if container_pid else None
                if elapsed >= warmup_sec and container_pid and dt > 0.1:
                    if prev_ticks is not None and cur_ticks is not None:
                        cpu = ((cur_ticks - prev_ticks) / CLK_TCK) / dt * 100.0
                        rss = read_proc_rss_mb(container_pid) or 0.0
                        tot_m.cpu_samples.append(cpu)
                        tot_m.rss_samples.append(rss)

                prev_t = now
                prev_ticks = cur_ticks

                if out_json.exists() and out_json.stat().st_size > 0:
                    time.sleep(0.3)
                    break
        finally:
            kill_process_group(proc)

    if proc_exit_err is not None:
        raise RuntimeError(proc_exit_err)
    if not out_json.exists() or out_json.stat().st_size == 0:
        raise RuntimeError(f"Case {case_id} failed to produce {out_json}")
    verify_log_markers(log_path, required_markers, case_id)

    data = json.loads(out_json.read_text(encoding="utf-8"))
    return {
        "case_id": case_id,
        "stack": stack_name,
        "profile": profile_label,
        "transport": transport_desc,
        "bench": data,
        "pub_proc": None,
        "sub_proc": None,
        "total_proc": summarize_samples(tot_m),
    }


def run_benchmark_suite(
    profiles_arg: str = "all",
    cases_arg: str = "all",
    stream_mode_arg: str = "rgbd",
    rs2_backend_arg: str = "apt",
    warmup_sec: float = 8.0,
    measure_sec: float = 30.0,
    cooldown_sec: float = 10.0,
    timeout_sec: float = 75.0,
    out_path: str = "/tmp/bench_4way_results.json",
    on_case_start: Optional[Callable[[int, int, str, str, str, str, str], None]] = None,
    print_summary: bool = True,
    enable_preview: bool = False,
) -> Dict:
    """Execute requested benchmark cases, write JSON report, and return payload dict."""
    backend_mode = rs2_backend_arg.strip().lower()
    if backend_mode not in ("apt", "v4l2", "rsusb", "auto"):
        raise RuntimeError(f"Unsupported --rs2-backend='{rs2_backend_arg}'. Valid: apt, v4l2, rsusb, auto")
    sm_arg = stream_mode_arg.strip().lower()
    if sm_arg not in ("rgbd", "color", "ir_stereo", "single_all"):
        raise RuntimeError(f"Unsupported --stream-mode='{stream_mode_arg}'. Valid: rgbd, color, ir_stereo, single_all")
    stream_modes = ["color", "ir_stereo"] if sm_arg == "single_all" else [sm_arg]

    verify_usb3()
    if not SHM_XML.is_file():
        raise RuntimeError(f"Missing SHM XML: {SHM_XML}")

    if profiles_arg.strip().lower() == "all":
        profiles = list(ALL_PROFILES)
    else:
        wanted = {p.strip() for p in profiles_arg.split(",") if p.strip()}
        profiles = [p for p in ALL_PROFILES if p[1] in wanted or p[0] in wanted]
        if not profiles:
            raise RuntimeError(f"No matching profiles for --profiles={profiles_arg}")

    if cases_arg.strip().lower() == "all":
        wanted_cases = {"A", "B", "C", "D"}
    else:
        wanted_cases = {c.strip().upper() for c in cases_arg.split(",") if c.strip()}
        invalid = wanted_cases - {"A", "B", "C", "D"}
        if invalid:
            raise RuntimeError(f"Unsupported case(s): {sorted(invalid)}. Valid: A, B, C, D")

    total_cases = sum(
        len([c for c in ("A", "B", "C", "D") if c in wanted_cases and not (c == "C" and sm == "ir_stereo")])
        for sm in stream_modes
        for _ in profiles
    )
    step = 0
    results: List[Dict] = []

    def _notify(cid: str, letter: str, sm: str, label: str, backend: str, default_msg: str) -> None:
        nonlocal step
        step += 1
        if on_case_start is not None:
            on_case_start(step, total_cases, cid, letter, sm, label, backend)
        else:
            print(default_msg, flush=True)

    for sm in stream_modes:
        cid_prefix = "" if sm == "rgbd" else ("COLOR_" if sm == "color" else "IR_")
        d_markers = (
            ["rgb_aligned_pc_depth_frame", "Vulkan 1.3 Compute initialized"]
            if sm == "rgbd"
            else ["bypass_only"]
        )
        d_stack_tag = "Vulkan 1.3" if sm == "rgbd" else "Bypass"
        d_transport = (
            "Vulkan 1.3 Compute + QIRP DMA-BUF Zero-Copy (intra-process component_container_mt)"
            if sm == "rgbd"
            else (
                "Bypass + QIRP DMA-BUF Zero-Copy (intra-process component_container_mt)"
                if sm == "color"
                else "Bypass + ROS 2 Intra-Process UniquePtr (component_container_mt, IR mono8)"
            )
        )

        for idx, label, rs_prof in profiles:
            prof_backend = ("rsusb" if (label == "1280x720@30" and sm != "color") else "apt") if backend_mode == "auto" else backend_mode
            if prof_backend == "rsusb" and not (INSTALL_ROOT / "librealsense-rsusb/lib/librealsense2.so.2.59").is_file():
                raise RuntimeError(
                    f"RSUSB backend requested for {label} but {INSTALL_ROOT / 'librealsense-rsusb/lib/librealsense2.so.2.59'} not found. "
                    "Build sdk/librealsense with -DFORCE_RSUSB_BACKEND=ON (see scripts/build_all.sh)."
                )
            lrs_ver = "2.59.1"
            legacy_backend = "rsusb" if prof_backend == "rsusb" else "apt"
            legacy_lrs_ver = "2.59.1"

            if "A" in wanted_cases:
                cid = f"{cid_prefix}A{idx}"
                _notify(
                    cid, "A", sm, label, legacy_backend,
                    f"=== Running {cid} [{sm}]: Upstream realsense-ros (4.59.1 + {legacy_lrs_ver} {legacy_backend}) + Inter-Process ({label}) ===",
                )
                res = run_external_case(
                    cid,
                    f"Upstream realsense-ros (4.59.1 + {legacy_lrs_ver} {legacy_backend}) + Inter-Process",
                    label,
                    rs_prof,
                    APT_CAMERA_EXEC,
                    build_legacy_env(legacy_backend),
                    use_neon_param=True,
                    required_markers=["RealSense ROS v4.59.1", f"Running with LibRealSense v{legacy_lrs_ver}"],
                    warmup_sec=warmup_sec,
                    measure_sec=measure_sec,
                    timeout_sec=timeout_sec,
                    stream_mode=sm,
                    enable_preview=enable_preview,
                )
                res["rs2_backend"] = legacy_backend
                res["stream_mode"] = sm
                results.append(res)
                time.sleep(cooldown_sec)

            if "B" in wanted_cases:
                cid = f"{cid_prefix}B{idx}"
                _notify(
                    cid, "B", sm, label, legacy_backend,
                    f"=== Running {cid} [{sm}]: Upstream realsense-ros (4.59.1 + {legacy_lrs_ver} {legacy_backend}) + Intra-Process ({label}) ===",
                )
                out_b = f"/tmp/bench_unified_{cid}.json"
                res = run_container_case(
                    cid,
                    f"Upstream realsense-ros (4.59.1 + {legacy_lrs_ver} {legacy_backend}) + Intra-Process",
                    label,
                    "ROS 2 Intra-Process UniquePtr (standard sensor_msgs)",
                    [
                        "ros2", "launch", "realsense_benchmark", "bench_legacy_intra.launch.py",
                        f"stream_mode:={sm}",
                        f"depth_profile:={rs_prof}",
                        f"color_profile:={rs_prof}",
                        f"infra_profile:={rs_prof}",
                        f"warmup_sec:={warmup_sec}",
                        f"measure_sec:={measure_sec}",
                        f"out_json:={out_b}",
                        f"enable_preview:={'true' if enable_preview else 'false'}",
                    ],
                    build_legacy_env(legacy_backend),
                    required_markers=["RealSense ROS v4.59.1", f"Running with LibRealSense v{legacy_lrs_ver}"],
                    warmup_sec=warmup_sec,
                    measure_sec=measure_sec,
                    timeout_sec=timeout_sec,
                )
                res["rs2_backend"] = legacy_backend
                res["stream_mode"] = sm
                results.append(res)
                time.sleep(cooldown_sec)

            if "C" in wanted_cases and sm != "ir_stereo":
                cid = f"{cid_prefix}C{idx}"
                _notify(
                    cid, "C", sm, label, prof_backend,
                    f"=== Running {cid} [{sm}]: realsense-ros (4.59.2 + {lrs_ver} {prof_backend}) + QIRP Zero-Copy ({label}) ===",
                )
                out_c = f"/tmp/bench_unified_{cid}.json"
                res = run_container_case(
                    cid,
                    f"realsense-ros (4.59.2 + {lrs_ver} {prof_backend}) + QIRP Zero-Copy",
                    label,
                    "QIRP DMA-BUF Zero-Copy (intra-process component_container_mt)",
                    [
                        "ros2", "launch", "realsense_benchmark", "bench_realsense_ros.launch.py",
                        f"stream_mode:={sm}",
                        f"depth_profile:={rs_prof}",
                        f"color_profile:={rs_prof}",
                        f"infra_profile:={rs_prof}",
                        f"warmup_sec:={warmup_sec}",
                        f"measure_sec:={measure_sec}",
                        f"out_json:={out_c}",
                        "use_standard_msgs:=false",
                        f"enable_preview:={'true' if enable_preview else 'false'}",
                    ],
                    build_workspace_env(prof_backend),
                    required_markers=["RealSense ROS v4.59.2", f"Running with LibRealSense v{lrs_ver}"],
                    warmup_sec=warmup_sec,
                    measure_sec=measure_sec,
                    timeout_sec=timeout_sec,
                )
                res["rs2_backend"] = prof_backend
                res["stream_mode"] = sm
                results.append(res)
                time.sleep(cooldown_sec)

            if "D" in wanted_cases:
                cid = f"{cid_prefix}D{idx}"
                _notify(
                    cid, "D", sm, label, prof_backend,
                    f"=== Running {cid} [{sm}]: realsense-qcom-bolt ({d_stack_tag} + {lrs_ver} {prof_backend}) ({label}) ===",
                )
                out_d = f"/tmp/bench_unified_{cid}.json"
                res = run_container_case(
                    cid,
                    f"realsense-qcom-bolt ({d_stack_tag} + {lrs_ver} {prof_backend})",
                    label,
                    d_transport,
                    [
                        "ros2", "launch", "realsense_benchmark", "bench_bolt.launch.py",
                        f"stream_mode:={sm}",
                        f"depth_profile:={rs_prof}",
                        f"color_profile:={rs_prof}",
                        f"infra_profile:={rs_prof}",
                        f"warmup_sec:={warmup_sec}",
                        f"measure_sec:={measure_sec}",
                        f"out_json:={out_d}",
                        f"use_standard_msgs:={'true' if sm == 'ir_stereo' else 'false'}",
                        f"enable_preview:={'true' if enable_preview else 'false'}",
                    ],
                    build_workspace_env(prof_backend),
                    required_markers=d_markers,
                    warmup_sec=warmup_sec,
                    measure_sec=measure_sec,
                    timeout_sec=timeout_sec,
                )
                res["rs2_backend"] = prof_backend
                res["stream_mode"] = sm
                results.append(res)
                time.sleep(cooldown_sec)

    payload = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "stream_mode": sm_arg,
        "warmup_sec": warmup_sec,
        "measure_sec": measure_sec,
        "shm_xml": str(SHM_XML),
        "results": results,
    }
    Path(out_path).write_text(json.dumps(payload, indent=2), encoding="utf-8")

    if print_summary:
        print("\n=== SUMMARY ===")
        for r in results:
            topics = r["bench"]["topics"]
            topic_parts = [
                f"{_short_topic_label(t)}={v['hz']:.2f}Hz(avg={v['delay_ms_avg']:.1f}ms,fd={v['valid_dmabuf_fd_count']}/{v['count']})"
                for t, v in topics.items()
            ]
            pub_cpu = r["pub_proc"]["cpu_avg_pct"] if r["pub_proc"] else None
            tot_cpu = r["total_proc"]["cpu_avg_pct"]
            tot_rss = r["total_proc"]["rss_avg_mb"]
            pub_str = f"pub_cpu={pub_cpu:.1f}% " if pub_cpu is not None else ""
            print(
                f"{r['case_id']} [{r.get('stream_mode', 'rgbd')} {r['profile']}] {r['stack']}: "
                f"{' '.join(topic_parts)} | {pub_str}tot_cpu={tot_cpu:.1f}% tot_rss={tot_rss:.1f}MB"
            )
    return payload


def main() -> int:
    parser = argparse.ArgumentParser(description="Run unified 4-way RealSense benchmark (Case A/B/C/D).")
    parser.add_argument("--warmup-sec", type=float, default=8.0)
    parser.add_argument("--measure-sec", type=float, default=30.0)
    parser.add_argument("--timeout-sec", type=float, default=75.0)
    parser.add_argument("--cooldown-sec", type=float, default=10.0)
    parser.add_argument("--profiles", type=str, default="all", help="Comma-separated profile labels or 'all' (e.g. 848x480@60)")
    parser.add_argument("--cases", type=str, default="all", help="Comma-separated case letters (A,B,C,D) or 'all'")
    parser.add_argument(
        "--stream-mode",
        type=str,
        default="rgbd",
        help="Active stream mode: rgbd (default, 3-topic fusion), color (Color only), ir_stereo (IR1+IR2 only; skips Case C), or single_all (color then ir_stereo)",
    )
    parser.add_argument(
        "--rs2-backend",
        type=str,
        default="apt",
        help="librealsense backend: apt/v4l2 (default, APT 2.59.1), rsusb (workspace 2.59.1 libusb), or auto (apt for 640/848, rsusb for 1280x720@30 across all cases A-D)",
    )
    parser.add_argument("--out", type=str, default="/tmp/bench_4way_results.json")
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Publish downsampled/throttled /preview/color/image_raw and /preview/points for remote RViz2.",
    )
    args = parser.parse_args()

    run_benchmark_suite(
        profiles_arg=args.profiles,
        cases_arg=args.cases,
        stream_mode_arg=args.stream_mode,
        rs2_backend_arg=args.rs2_backend,
        warmup_sec=args.warmup_sec,
        measure_sec=args.measure_sec,
        cooldown_sec=args.cooldown_sec,
        timeout_sec=args.timeout_sec,
        out_path=args.out,
        print_summary=True,
        enable_preview=args.preview,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
