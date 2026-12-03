#!/usr/bin/env python3
# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0
"""User-facing terminal benchmark runner and formatted table printer.

Directly invokes bench_unified.run_benchmark_suite() (Case A-B-C-D) and prints
a concise per-metric comparison table to the terminal.
"""

import argparse
import atexit
import json
import sys
import threading
from pathlib import Path
from typing import Dict, Optional, Tuple

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

from bench_unified import run_benchmark_suite  # noqa: E402

try:
    from rich import box
    from rich.console import Console
    from rich.table import Table
    from rich.text import Text

    HAS_RICH = True
except ImportError:
    HAS_RICH = False


CASE_PROGRESS_LABELS = {
    "A": "realsense-ros (Official) · Inter-Process",
    "B": "realsense-ros (Official) · Intra-Process",
    "C": "realsense-ros (QIRP) · Intra-Process",
    "D": "realsense-qcom-bolt (Vulkan+QIRP) · Intra-Process",
}


def _find_topic(topics: Dict[str, dict], suffix: str) -> Optional[dict]:
    for name, data in topics.items():
        if name.endswith(suffix):
            return data
    return None


def _case_letter(case_id: str) -> str:
    for ch in case_id:
        if ch in ("A", "B", "C", "D"):
            return ch
    return case_id


def _backend_display(raw: str) -> str:
    return "v4l2" if raw == "apt" else raw


def _fd_ratio_str(topic: Optional[dict]) -> Tuple[str, bool]:
    if not topic:
        return "-", True
    cnt = int(topic.get("count", 0))
    fd = int(topic.get("valid_dmabuf_fd_count", 0))
    if cnt <= 0:
        return "0/0", False
    pct = fd / cnt * 100.0
    return f"{fd}/{cnt} ({pct:.0f}%)", fd == cnt


class _TuiTitlePublisher:
    """Latched TRANSIENT_LOCAL publisher for /monitor/title (supports late-joining and multiple TUIs)."""

    def __init__(self) -> None:
        self._node = None
        self._pub = None
        self._msg_type = None
        self._rclpy = None
        self._stop = threading.Event()
        self._spin_thread = None
        self._init_attempted = False

    def _ensure_init(self) -> bool:
        if self._init_attempted:
            return self._pub is not None
        self._init_attempted = True
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String

            if not rclpy.ok():
                rclpy.init(args=None)
            self._rclpy = rclpy
            self._msg_type = String
            self._node = rclpy.create_node("run_benchmark_title_pub")
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self._pub = self._node.create_publisher(String, "/monitor/title", qos)
            executor = SingleThreadedExecutor()
            executor.add_node(self._node)

            def _spin() -> None:
                while not self._stop.is_set() and rclpy.ok():
                    try:
                        executor.spin_once(timeout_sec=0.1)
                    except Exception:
                        break
                try:
                    executor.remove_node(self._node)
                except Exception:
                    pass

            self._spin_thread = threading.Thread(target=_spin, daemon=True)
            self._spin_thread.start()
            atexit.register(self.close)
            return True
        except Exception:
            return False

    def set_title(self, title: str) -> None:
        if not self._ensure_init():
            return
        try:
            msg = self._msg_type()
            msg.data = title
            self._pub.publish(msg)
        except Exception:
            pass

    def close(self) -> None:
        self._stop.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=0.5)
            self._spin_thread = None
        try:
            if self._node is not None:
                self._node.destroy_node()
                self._node = None
            if self._rclpy is not None and self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:
            pass


_TUI_TITLE_CLIENT = _TuiTitlePublisher()


def _on_case_start(
    step: int, total: int, cid: str, letter: str, sm: str, profile: str, backend: str
) -> None:
    label = CASE_PROGRESS_LABELS.get(letter, cid)
    be = _backend_display(backend)
    sm_tag = f", {sm}" if sm != "rgbd" else ""
    title = f"{cid}: {label} ({profile}, {be}{sm_tag})"
    print(f"[{step}/{total}] Running {title}", flush=True)
    _TUI_TITLE_CLIENT.set_title(title)


def _print_rich_report(payload: dict) -> bool:
    results = payload.get("results", [])
    if not results:
        print("Error: No benchmark results found in JSON.", file=sys.stderr)
        return False

    profiles = list(dict.fromkeys(str(r.get("profile", "")) for r in results))
    multi_profile = len(profiles) > 1
    console = Console(width=1000)

    tbl = Table(
        box=box.SIMPLE_HEAVY,
        header_style="bold magenta",
        show_lines=False,
        pad_edge=False,
        expand=False,
    )
    tbl.add_column("Case", style="bold white", no_wrap=True, overflow="ignore")
    if multi_profile:
        tbl.add_column("Profile", no_wrap=True, overflow="ignore")
    tbl.add_column("Backend", justify="center", no_wrap=True, overflow="ignore")
    tbl.add_column("RGB\nFreq (Hz)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("RGB\nLatency (ms)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("Aligned Depth\nFreq (Hz)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("Aligned Depth\nLatency (ms)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("PointCloud\nFreq (Hz)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("PointCloud\nLatency (ms)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("PointCloud\nP95 (ms)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("RGB\nDMA-BUF", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("PointCloud\nDMA-BUF", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("Total\nCPU (%)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("CPU/Frame\n(ms/frame)", justify="right", no_wrap=True, overflow="ignore")
    tbl.add_column("Memory\nRSS (MB)", justify="right", no_wrap=True, overflow="ignore")

    all_ok = True
    prev_prof = None

    for r in results:
        cid = str(r.get("case_id", "?"))
        prof = str(r.get("profile", "-"))
        letter = _case_letter(cid)

        if multi_profile and prev_prof is not None and prof != prev_prof:
            tbl.add_section()
        prev_prof = prof

        topics = r.get("bench", {}).get("topics", {})
        c_t = _find_topic(topics, "/color/image_raw")
        a_t = _find_topic(topics, "/aligned_depth_to_color/image_raw")
        p_t = _find_topic(topics, "/points")

        c_hz = f"{c_t['hz']:.2f}" if c_t else "-"
        c_lat = f"{c_t['delay_ms_avg']:.1f}" if c_t else "-"
        a_hz = f"{a_t['hz']:.2f}" if a_t else "-"
        a_lat = f"{a_t['delay_ms_avg']:.1f}" if a_t else "-"
        p_hz = f"{p_t['hz']:.2f}" if p_t else "-"
        p_lat = f"{p_t['delay_ms_avg']:.1f}" if p_t else "-"
        p_p95 = f"{p_t['delay_ms_p95']:.1f}" if p_t else "-"

        c_fd_str, c_fd_ok = _fd_ratio_str(c_t)
        p_fd_str, p_fd_ok = _fd_ratio_str(p_t)
        if letter in ("C", "D"):
            if (c_t is not None and not c_fd_ok) or (p_t is not None and not p_fd_ok):
                all_ok = False
            c_fd_cell = Text("100%" if c_fd_ok else c_fd_str, style="bold green" if c_fd_ok else "bold red") if c_t else Text("-", style="dim")
            p_fd_cell = Text("100%" if p_fd_ok else p_fd_str, style="bold green" if p_fd_ok else "bold red") if p_t else Text("-", style="dim")
        else:
            c_fd_cell = Text("0%", style="dim") if c_t else Text("-", style="dim")
            p_fd_cell = Text("0%", style="dim") if p_t else Text("-", style="dim")

        for t in (c_t, a_t, p_t):
            if t is not None and (t.get("count", 0) <= 0 or t.get("width", 0) <= 0):
                all_ok = False

        tot_cpu = float(r.get("total_proc", {}).get("cpu_avg_pct", 0.0))
        tot_rss = float(r.get("total_proc", {}).get("rss_avg_mb", 0.0))
        ref_hz = float((p_t or c_t or {}).get("hz", 0.0))
        cpu_ms_f = (tot_cpu * 10.0 / ref_hz) if ref_hz > 0.0 else 0.0

        row = [cid]
        if multi_profile:
            row.append(prof)
        row.extend([
            _backend_display(str(r.get("rs2_backend", "-"))),
            c_hz,
            c_lat,
            a_hz,
            a_lat,
            p_hz,
            p_lat,
            p_p95,
            c_fd_cell,
            p_fd_cell,
            f"{tot_cpu:.1f}",
            f"{cpu_ms_f:.2f}",
            f"{tot_rss:.1f}",
        ])
        tbl.add_row(*row)

    console.print()
    console.print(tbl)
    if not all_ok:
        console.print("[bold red]WARNING: Integrity check failed (zero frames or DMA-BUF FD < 100%).[/bold red]")
    return all_ok


def _print_plain_report(payload: dict) -> bool:
    results = payload.get("results", [])
    all_ok = bool(results)
    print()
    for r in results:
        cid = r.get("case_id", "?")
        prof = r.get("profile", "?")
        topics = r.get("bench", {}).get("topics", {})
        p_t = _find_topic(topics, "/points") or _find_topic(topics, "/color/image_raw")
        hz = p_t["hz"] if p_t else 0.0
        lat = p_t["delay_ms_avg"] if p_t else 0.0
        tot_cpu = r.get("total_proc", {}).get("cpu_avg_pct", 0.0)
        tot_rss = r.get("total_proc", {}).get("rss_avg_mb", 0.0)
        print(
            f"  {cid:<4} [{prof:<11}] "
            f"{_backend_display(str(r.get('rs2_backend', '-'))):<5} "
            f"hz={hz:6.2f} avg={lat:6.1f}ms cpu={tot_cpu:5.1f}% rss={tot_rss:5.1f}MB"
        )
    return all_ok


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run Case A-B-C-D RealSense benchmark and print a concise terminal table."
    )
    parser.add_argument(
        "--profiles",
        default="all",
        help="Comma-separated profiles or 'all' (640x360@90, 848x480@60, 1280x720@30). Default: all",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="Shortcut for single-profile quick benchmark (--profiles 848x480@60).",
    )
    parser.add_argument("--cases", default="A,B,C,D", help="Cases to run (default: A,B,C,D)")
    parser.add_argument("--stream-mode", default="rgbd", help="Stream mode: rgbd, color, ir_stereo (default: rgbd)")
    parser.add_argument(
        "--rs2-backend",
        default="auto",
        choices=["auto", "apt", "rsusb"],
        help="librealsense2 backend (default: auto -> 640/848 v4l2, 1280x720@30 rsusb)",
    )
    parser.add_argument("--warmup-sec", type=float, default=8.0)
    parser.add_argument("--measure-sec", type=float, default=30.0)
    parser.add_argument("--cooldown-sec", type=float, default=10.0)
    parser.add_argument("--timeout-sec", type=float, default=75.0)
    parser.add_argument("--out", default="/tmp/bench_user_report.json", help="Output JSON path")
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Publish downsampled/throttled /preview/color/image_raw and /preview/points for remote RViz2.",
    )
    parser.add_argument(
        "--from-json",
        default="",
        help="Skip execution and render terminal table from an existing bench_unified JSON file.",
    )
    args = parser.parse_args()

    json_path = Path(args.from_json) if args.from_json else Path(args.out)

    if args.from_json:
        if not json_path.is_file():
            print(f"Error: Result JSON not found: {json_path}", file=sys.stderr)
            return 1
        payload = json.loads(json_path.read_text(encoding="utf-8"))
    else:
        profiles = "848x480@60" if args.quick else args.profiles
        payload = run_benchmark_suite(
            profiles_arg=profiles,
            cases_arg=args.cases,
            stream_mode_arg=args.stream_mode,
            rs2_backend_arg=args.rs2_backend,
            warmup_sec=args.warmup_sec,
            measure_sec=args.measure_sec,
            cooldown_sec=args.cooldown_sec,
            timeout_sec=args.timeout_sec,
            out_path=str(json_path),
            on_case_start=_on_case_start,
            print_summary=False,
            enable_preview=args.preview,
        )

    ok = _print_rich_report(payload) if HAS_RICH else _print_plain_report(payload)
    print(f"Raw JSON saved at: {json_path}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
