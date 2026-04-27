#!/usr/bin/env python3
"""
临时 RealSense **彩色** UDP 推流（MPEG-TS / H.264），逻辑参考 ``auto_dual_realsense_test.py``：
双流 1280×720@30（color + depth），仅将 **BGR 彩色** 送入 ffmpeg stdin，持续推送到 ``--udp``，
**Ctrl+C** 结束。

依赖：``pyrealsense2``、``numpy``、系统 ``ffmpeg``。

设备：``--serial`` 或环境变量 ``REALSENSE_SERIAL``；均未指定时使用当前已连接设备中按序列号排序后的第一台。

示例::

    python rsserver/temp_udp_stream.py
    python rsserver/temp_udp_stream.py --udp udp://127.0.0.1:18080/
    REALSENSE_SERIAL=xxxx python rsserver/temp_udp_stream.py --serial xxxx
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import threading
import time
from typing import List, Optional

import numpy as np
import pyrealsense2 as rs

_WIDTH = 1280
_HEIGHT = 720
_FPS = 30

streaming = True


def _list_device_serials() -> List[str]:
    ctx = rs.context()
    serials: List[str] = []
    for d in ctx.query_devices():
        try:
            serials.append(d.get_info(rs.camera_info.serial_number))
        except RuntimeError:
            continue
    return serials


def _resolve_serial(cli_serial: Optional[str]) -> Optional[str]:
    env = os.environ.get("REALSENSE_SERIAL", "").strip()
    if cli_serial and cli_serial.strip():
        s = cli_serial.strip()
        available = set(_list_device_serials())
        if s not in available:
            print(f"错误: 序列号 {s!r} 不在当前设备中: {sorted(available)}", file=sys.stderr)
            sys.exit(2)
        return s
    if env:
        available = set(_list_device_serials())
        if env not in available:
            print(f"错误: REALSENSE_SERIAL={env!r} 不在当前设备中: {sorted(available)}", file=sys.stderr)
            sys.exit(2)
        return env
    serials = sorted(_list_device_serials())
    if not serials:
        print("错误: 未检测到 RealSense 设备", file=sys.stderr)
        sys.exit(2)
    return serials[0]


def _ffmpeg_cmd(udp_url: str) -> List[str]:
    return [
        "ffmpeg",
        "-y",
        "-f",
        "rawvideo",
        "-vcodec",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        f"{_WIDTH}x{_HEIGHT}",
        "-r",
        str(_FPS),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-preset",
        "ultrafast",
        "-tune",
        "zerolatency",
        "-g",
        "30",
        "-x264opts",
        "repeat-headers=1",
        "-f",
        "mpegts",
        "-tune",
        "zerolatency",
        udp_url,
    ]


def rgb_streamer(pipeline: rs.pipeline, udp_url: str) -> None:
    proc = subprocess.Popen(
        _ffmpeg_cmd(udp_url),
        stdin=subprocess.PIPE,
    )
    try:
        while streaming:
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            color = frames.get_color_frame()
            if color and proc.stdin:
                img = np.asanyarray(color.get_data())
                proc.stdin.write(img.tobytes())
    except (BrokenPipeError, RuntimeError):
        pass
    finally:
        try:
            if proc.stdin:
                proc.stdin.close()
        except BrokenPipeError:
            pass
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            proc.kill()


def main() -> int:
    global streaming

    parser = argparse.ArgumentParser(description="RealSense 彩色 UDP MPEG-TS 临时推流（Ctrl+C 停止）")
    parser.add_argument(
        "--udp",
        default="udp://192.168.1.193:18080/",
        help="ffmpeg 输出 UDP 地址",
    )
    parser.add_argument(
        "--serial",
        default=None,
        help="相机序列号；默认同环境变量 REALSENSE_SERIAL，再无则选第一台已连接设备",
    )
    args = parser.parse_args()

    serial = _resolve_serial(args.serial)
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, _WIDTH, _HEIGHT, rs.format.bgr8, _FPS)
    cfg.enable_stream(rs.stream.depth, _WIDTH, _HEIGHT, rs.format.z16, _FPS)

    pipeline = rs.pipeline()
    pipeline.start(cfg)

    print(f"RealSense 推流中 serial={serial} -> {args.udp}")
    print("按 Ctrl+C 停止")
    t = threading.Thread(target=rgb_streamer, args=(pipeline, args.udp), name="rs-rgb-udp")
    t.start()

    try:
        while t.is_alive():
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\n正在停止…", file=sys.stderr)
    finally:
        streaming = False
        t.join(timeout=15.0)
        try:
            pipeline.stop()
        except RuntimeError:
            pass

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
