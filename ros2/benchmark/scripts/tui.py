#!/usr/bin/env python3
# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0
"""Rich-based TUI dashboard for RealSense StreamMetrics with btop-style Braille CPU history."""

from collections import deque
from dataclasses import dataclass, field
import math
import signal
import sys
import threading
import time
from typing import Deque, List, Optional, Sequence

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from realsense_benchmark.msg import StreamMetrics
from std_msgs.msg import String
from rich import box
from rich.console import Console, Group
from rich.live import Live
from rich.panel import Panel
from rich.table import Table
from rich.text import Text


# Unicode Braille dot bitmasks for 2x4 subpixel cells:
# Left column (x=0): rows 0..3 top-to-bottom -> bits 0x01, 0x02, 0x04, 0x40
# Right column (x=1): rows 0..3 top-to-bottom -> bits 0x08, 0x10, 0x20, 0x80
_BRAILLE_LEFT = (0x01, 0x02, 0x04, 0x40)
_BRAILLE_RIGHT = (0x08, 0x10, 0x20, 0x80)
_GRAPH_ROWS = 5
_HISTORY_MAX = 320
_CPU_RECORD_INTERVAL_SEC = 0.45


@dataclass
class DashboardState:
    title: str
    metrics: Optional[StreamMetrics] = None
    last_rx_monotonic: float = 0.0
    last_cpu_record_monotonic: float = 0.0
    rx_count: int = 0
    title_updated_at: str = ""
    cam_cpu_history: List[float] = field(default_factory=list)
    sys_cpu_history: List[float] = field(default_factory=list)


class StreamDashboardNode(Node):
    def __init__(self) -> None:
        super().__init__("stream_dashboard_tui")

        self.metrics_topic = str(
            self.declare_parameter("metrics_topic", "/monitor/stream_metrics").value
        )
        self.title_topic = str(
            self.declare_parameter("title_topic", "/monitor/title").value
        )
        init_title = str(
            self.declare_parameter("title", "RealSense Stream Monitor").value
        )
        self.refresh_hz = max(
            1.0, float(self.declare_parameter("refresh_hz", 4.0).value)
        )
        self.stale_sec = max(
            0.5, float(self.declare_parameter("stale_sec", 1.5).value)
        )

        self._lock = threading.Lock()
        self._state = DashboardState(title=init_title)
        self._cam_hist: Deque[float] = deque(maxlen=_HISTORY_MAX)
        self._sys_hist: Deque[float] = deque(maxlen=_HISTORY_MAX)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        title_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._sub = self.create_subscription(
            StreamMetrics, self.metrics_topic, self._on_metrics, qos
        )
        self._title_sub = self.create_subscription(
            String, self.title_topic, self._on_title_msg, title_qos
        )

    def _on_metrics(self, msg: StreamMetrics) -> None:
        now = time.monotonic()
        with self._lock:
            self._state.metrics = msg
            self._state.last_rx_monotonic = now
            self._state.rx_count += 1
            if (
                self._state.last_cpu_record_monotonic == 0.0
                or (now - self._state.last_cpu_record_monotonic) >= _CPU_RECORD_INTERVAL_SEC
            ):
                self._cam_hist.append(max(0.0, float(msg.camera_cpu_pct)))
                self._sys_hist.append(max(0.0, min(100.0, float(msg.system_cpu_pct))))
                self._state.last_cpu_record_monotonic = now

    def _apply_title(self, new_title: str) -> None:
        with self._lock:
            if new_title != self._state.title:
                self._state.metrics = None
                self._state.last_rx_monotonic = 0.0
                self._state.rx_count = 0
            self._state.title = new_title
            self._state.title_updated_at = time.strftime("%H:%M:%S")

    def _on_title_msg(self, msg: String) -> None:
        new_title = msg.data.strip()
        if new_title:
            self._apply_title(new_title)

    def snapshot(self) -> DashboardState:
        with self._lock:
            return DashboardState(
                title=self._state.title,
                metrics=self._state.metrics,
                last_rx_monotonic=self._state.last_rx_monotonic,
                last_cpu_record_monotonic=self._state.last_cpu_record_monotonic,
                rx_count=self._state.rx_count,
                title_updated_at=self._state.title_updated_at,
                cam_cpu_history=list(self._cam_hist),
                sys_cpu_history=list(self._sys_hist),
            )


def _rate_style(hz: float) -> str:
    if hz >= 55.0:
        return "bold green"
    if hz >= 25.0:
        return "bold cyan"
    if hz > 0.0:
        return "bold yellow"
    return "dim"


def _jitter_style(ms: float) -> str:
    if ms <= 3.0:
        return "green"
    if ms <= 8.0:
        return "yellow"
    return "bold red"


def _cpu_value_style(ratio: float) -> str:
    if ratio < 0.45:
        return "bold green"
    if ratio < 0.75:
        return "bold yellow"
    return "bold red"


def _row_gradient_style(row_idx: int, total_rows: int) -> str:
    """btop-style vertical gradient: red at top, yellow in middle, green at bottom."""
    frac_from_bottom = 1.0 - (row_idx / max(1, total_rows - 1))
    if frac_from_bottom >= 0.75:
        return "bright_red"
    if frac_from_bottom >= 0.50:
        return "yellow"
    if frac_from_bottom >= 0.25:
        return "green"
    return "bright_green"


def render_braille_graph(
    samples: Sequence[float], max_val: float, width_chars: int, height_rows: int = _GRAPH_ROWS
) -> Text:
    """Render a right-aligned filled btop-style Unicode Braille history graph."""
    width_chars = max(12, width_chars)
    total_cols = width_chars * 2
    total_levels = height_rows * 4
    scale = max(1.0, max_val)

    # Pad left with zeros so newest sample sits on the right edge
    if len(samples) >= total_cols:
        series = list(samples[-total_cols:])
    else:
        series = [0.0] * (total_cols - len(samples)) + list(samples)

    levels = [
        max(0, min(total_levels, int(round((v / scale) * total_levels))))
        for v in series
    ]

    out = Text()
    for row in range(height_rows):
        row_top_level = total_levels - row * 4
        row_bottom_level = row_top_level - 4
        chars: List[str] = []
        for cx in range(width_chars):
            l_lvl = levels[cx * 2]
            r_lvl = levels[cx * 2 + 1]
            bits = 0
            for sub in range(4):
                dot_level = row_top_level - sub
                if l_lvl >= dot_level:
                    bits |= _BRAILLE_LEFT[sub]
                if r_lvl >= dot_level:
                    bits |= _BRAILLE_RIGHT[sub]
            chars.append(chr(0x2800 | bits))
        style = _row_gradient_style(row, height_rows)
        out.append("".join(chars), style=style)
        if row < height_rows - 1:
            out.append("\n")
    return out


def _build_cpu_panel(
    panel_title: str,
    subtitle: str,
    samples: Sequence[float],
    max_scale: float,
    border_style: str,
    graph_width: int,
    warn_ref: float,
    graph_rows: int = _GRAPH_ROWS,
) -> Panel:
    cur = samples[-1] if samples else 0.0
    avg = (sum(samples) / len(samples)) if samples else 0.0
    peak = max(samples) if samples else 0.0

    stat_line = Table.grid(expand=True)
    stat_line.add_column(justify="left", ratio=2)
    stat_line.add_column(justify="right", ratio=3)

    cur_text = Text(f"{cur:5.1f}%", style=_cpu_value_style(cur / max(1.0, warn_ref)))
    if subtitle:
        cur_text.append(f"  {subtitle}", style="dim")

    meta_text = Text(
        f"avg {avg:4.1f}%  max {peak:4.1f}%  [0..{max_scale:.0f}%]",
        style="dim",
    )
    stat_line.add_row(cur_text, meta_text)

    graph = render_braille_graph(samples, max_scale, graph_width, graph_rows)
    return Panel(
        Group(stat_line, graph),
        title=f"[bold white]{panel_title}[/bold white]",
        border_style=border_style,
        box=box.ROUNDED,
        padding=(0, 1),
    )


def render_dashboard(
    node: StreamDashboardNode, console_width: int = 100, console_height: int = 34
) -> Group:
    st = node.snapshot()
    now = time.monotonic()

    if st.metrics is None:
        status_label = "WAITING"
        status_style = "bold yellow"
        age_str = "-"
    else:
        age = now - st.last_rx_monotonic
        age_str = f"{age:.2f}s ago"
        if age <= node.stale_sec:
            status_label = "LIVE"
            status_style = "bold green"
        else:
            status_label = "STALE"
            status_style = "bold red"

    header_grid = Table.grid(expand=True)
    header_grid.add_column(justify="left", ratio=4)
    header_grid.add_column(justify="right", ratio=1)

    title_text = Text(st.title, style="bold white")

    badge = Text(f" {status_label} ", style=f"{status_style} reverse")
    header_grid.add_row(title_text, badge)

    title_panel = Panel(
        header_grid,
        title="[bold cyan]VENTUNO Q RealSense Telemetry[/bold cyan]",
        border_style="cyan",
        box=box.ROUNDED,
        padding=(0, 1),
    )

    tbl = Table(
        box=box.SIMPLE_HEAVY,
        expand=True,
        header_style="bold magenta",
        show_lines=True,
        padding=(0, 1),
        collapse_padding=True,
    )
    tbl.add_column("Stream", justify="left", style="bold white", no_wrap=True)
    tbl.add_column("Freq\n(Hz)", justify="right", no_wrap=True)
    tbl.add_column("Jitter\n(ms)", justify="right", no_wrap=True)
    tbl.add_column("Max dt\n(ms)", justify="right", no_wrap=True)
    tbl.add_column("Latency\n(ms)", justify="right", no_wrap=True)
    tbl.add_column("Lat Jit\n(ms)", justify="right", no_wrap=True)
    tbl.add_column("Frames", justify="right", no_wrap=True)

    m = st.metrics
    if m is None:
        tbl.add_row("RGB", "-", "-", "-", "-", "-", "0")
        tbl.add_row("Aligned Depth", "-", "-", "-", "-", "-", "0")
        tbl.add_row("PointCloud", "-", "-", "-", "-", "-", "0")
        win_str = "-"
    else:
        win_str = f"{m.window_sec:.1f}s"
        tbl.add_row(
            "RGB",
            Text(f"{m.color_hz:6.2f}", style=_rate_style(m.color_hz)),
            Text(f"{m.color_jitter_ms:5.2f}", style=_jitter_style(m.color_jitter_ms)),
            f"{m.color_max_interval_ms:5.2f}",
            f"{m.color_latency_ms:5.2f}",
            Text(
                f"{m.color_latency_jitter_ms:5.2f}",
                style=_jitter_style(m.color_latency_jitter_ms),
            ),
            f"{m.color_frame_count:,}",
        )
        tbl.add_row(
            "Aligned Depth",
            Text(f"{m.aligned_hz:6.2f}", style=_rate_style(m.aligned_hz)),
            Text(f"{m.aligned_jitter_ms:5.2f}", style=_jitter_style(m.aligned_jitter_ms)),
            f"{m.aligned_max_interval_ms:5.2f}",
            f"{m.aligned_latency_ms:5.2f}",
            Text(
                f"{m.aligned_latency_jitter_ms:5.2f}",
                style=_jitter_style(m.aligned_latency_jitter_ms),
            ),
            f"{m.aligned_frame_count:,}",
        )
        tbl.add_row(
            "PointCloud",
            Text(f"{m.pc_hz:6.2f}", style=_rate_style(m.pc_hz)),
            Text(f"{m.pc_jitter_ms:5.2f}", style=_jitter_style(m.pc_jitter_ms)),
            f"{m.pc_max_interval_ms:5.2f}",
            f"{m.pc_latency_ms:5.2f}",
            Text(
                f"{m.pc_latency_jitter_ms:5.2f}",
                style=_jitter_style(m.pc_latency_jitter_ms),
            ),
            f"{m.pc_frame_count:,}",
        )

    metrics_panel = Panel(
        tbl,
        title=f"[bold white]Stream Metrics[/bold white] [dim](win={win_str}, rx={st.rx_count}, last={age_str})[/dim]",
        border_style="bright_blue",
        box=box.ROUNDED,
        padding=(0, 0),
    )

    # Stacked full-width btop-style CPU panels: Pipeline CPU (Camera + Consumer) over System Total CPU
    # Fixed chrome height: title_panel (3) + metrics_panel (12) + 2 CPU panel frames/stats (6) = 21 lines
    graph_width = max(30, console_width - 6)
    graph_rows = max(3, (console_height - 21) // 2)

    if m is not None and m.camera_pid > 0:
        cam_name = m.camera_process_name or "camera"
        cam_title = f"Pipeline CPU (Camera + Consumer) · {cam_name}"
        cam_sub = f"PID {m.camera_pid} (100%=1 core)"
    else:
        cam_title = "Pipeline CPU (Camera + Consumer)"
        cam_sub = "process not detected"

    cam_peak = max(st.cam_cpu_history) if st.cam_cpu_history else 0.0
    cam_scale = max(100.0, math.ceil(cam_peak / 50.0) * 50.0)
    cam_panel = _build_cpu_panel(
        panel_title=cam_title,
        subtitle=cam_sub,
        samples=st.cam_cpu_history,
        max_scale=cam_scale,
        border_style="green",
        graph_width=graph_width,
        warn_ref=150.0,
        graph_rows=graph_rows,
    )

    cores = m.cpu_core_count if (m is not None and m.cpu_core_count > 0) else 0
    sys_sub = f"{cores} cores" if cores > 0 else ""
    sys_panel = _build_cpu_panel(
        panel_title="System Total CPU",
        subtitle=sys_sub,
        samples=st.sys_cpu_history,
        max_scale=100.0,
        border_style="magenta",
        graph_width=graph_width,
        warn_ref=100.0,
        graph_rows=graph_rows,
    )

    return Group(title_panel, metrics_panel, cam_panel, sys_panel)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = StreamDashboardNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    stop_event = threading.Event()

    def _handle_sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    def _spin_loop() -> None:
        while not stop_event.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)

    spin_thread = threading.Thread(target=_spin_loop, daemon=True)
    spin_thread.start()

    console = Console()
    use_alt_screen = console.is_terminal
    period = 1.0 / node.refresh_hz

    try:
        with Live(
            render_dashboard(node, console.width, console.height),
            console=console,
            screen=use_alt_screen,
            refresh_per_second=node.refresh_hz,
            transient=False,
        ) as live:
            while not stop_event.is_set() and rclpy.ok():
                live.update(render_dashboard(node, console.width, console.height))
                stop_event.wait(period)
    except KeyboardInterrupt:
        stop_event.set()
    finally:
        stop_event.set()
        spin_thread.join(timeout=1.0)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == "__main__":
    sys.exit(main())
