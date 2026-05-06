#!/usr/bin/env python3
"""
RealSense：实时打印 **对齐到彩色** 后深度图中心（默认取彩色内参主点 ppx/ppy，否则几何中心）的深度（毫米）。

独占一条 ``rs.pipeline``；勿与同机其它已打开 RealSense 的进程并行。

仓库根目录::

    python test-tool/rs_center_depth_live.py
    python test-tool/rs_center_depth_live.py --serial <序列号> -W 640 -H 480

Ctrl+C 退出。
"""

from __future__ import annotations

import argparse
import os
import signal
import sys
import time
from typing import Any, Tuple

import numpy as np

try:
    import pyrealsense2 as rs
except ImportError as e:
    print("需要 pyrealsense2:", e, file=sys.stderr)
    raise SystemExit(2)


def _median_depth_mm(
    depth_u16: np.ndarray,
    ui: int,
    vi: int,
    scale: float,
    *,
    half: int = 1,
) -> Tuple[int, float, str]:
    if depth_u16.ndim != 2:
        return -1, float("nan"), "bad shape"
    h, w = depth_u16.shape[0], depth_u16.shape[1]
    ui = max(0, min(w - 1, ui))
    vi = max(0, min(h - 1, vi))
    y0, y1 = max(0, vi - half), min(h, vi + half + 1)
    x0, x1 = max(0, ui - half), min(w, ui + half + 1)
    patch = np.asarray(depth_u16[y0:y1, x0:x1], dtype=np.float64)
    valid = patch > 0
    if not np.any(valid):
        return -3, float("nan"), "invalid"
    vals_m = patch[valid] * float(scale)
    return 0, float(np.median(vals_m)) * 1000.0, ""


def _center_uv_from_color_intrinsics(pipeline: Any, w: int, h: int) -> Tuple[int, int]:
    try:
        cp = pipeline.get_active_profile().get_stream(rs.stream.color).as_video_stream_profile()
        ci = cp.get_intrinsics()
        ui, vi = int(round(ci.ppx)), int(round(ci.ppy))
        if 0 <= ui < w and 0 <= vi < h:
            return ui, vi
    except Exception:
        pass
    return w // 2, h // 2


def main() -> int:
    p = argparse.ArgumentParser(description="实时打印 RealSense 中心点深度（对齐彩色，毫米）")
    p.add_argument("-W", "--width", type=int, default=1280, help="彩色/深度宽")
    p.add_argument("-H", "--height", type=int, default=720, help="彩色/深度高")
    p.add_argument("--fps", type=int, default=30, help="帧率")
    p.add_argument("--serial", type=str, default=None, help="设备序列号；默认环境变量 REALSENSE_SERIAL 或未设置时第一台")
    p.add_argument("--poll-ms", type=int, default=5000, help="wait_for_frames 超时 (ms)")
    p.add_argument("--every", type=int, default=1, help="每 N 帧打印一行，减轻刷屏")
    p.add_argument("--median-half", type=int, default=1, help="中心邻域半边长（中值滤波）")
    p.add_argument("--line-mode", choices=("stream", "line"), default="stream", help="stream=\\r 同行刷新；line=每帧一行")
    args = p.parse_args()

    serial = (args.serial or os.environ.get("REALSENSE_SERIAL") or "").strip() or None

    cfg = rs.config()
    print(serial)
    print(cfg)
    if serial:
        cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)

    pipeline = rs.pipeline()
    profile = pipeline.start(cfg)
    depth_sensor = profile.get_device().first_depth_sensor()
    scale = float(depth_sensor.get_depth_scale())
    align = rs.align(rs.stream.color)

    ui, vi = _center_uv_from_color_intrinsics(pipeline, args.width, args.height)

    shutdown = False

    def _sig(_s: int, _f: object) -> None:
        nonlocal shutdown
        shutdown = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    n_frame = 0
    t0 = time.time()
    print(f"中心采样像素 (u,v)=({ui},{vi})  depth_scale={scale:.6f} m/unit  Ctrl+C 退出", file=sys.stderr)

    try:
        while not shutdown:
            try:
                frames = pipeline.wait_for_frames(timeout_ms=args.poll_ms)
            except RuntimeError:
                continue
            aligned = align.process(frames)
            df = aligned.get_depth_frame()
            if not df:
                continue
            arr = np.asanyarray(df.get_data())
            n_frame += 1
            if n_frame % args.every != 0:
                continue

            dc, depth_mm, err = _median_depth_mm(arr, ui, vi, scale, half=args.median_half)
            ts = time.strftime("%H:%M:%S")
            if dc != 0:
                msg = f"[{ts}] frame={n_frame} center_depth_mm=invalid ({err}) uv=({ui},{vi})"
            else:
                msg = f"[{ts}] frame={n_frame} center_depth_mm={depth_mm:.2f} uv=({ui},{vi})"

            if args.line_mode == "stream":
                print(msg, end="\r", file=sys.stderr, flush=True)
            else:
                print(msg, file=sys.stderr, flush=True)

    finally:
        try:
            pipeline.stop()
        except Exception:
            pass
        dt = time.time() - t0
        print(file=sys.stderr)
        print(f"结束：共 {n_frame} 帧，约 {dt:.1f}s", file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
