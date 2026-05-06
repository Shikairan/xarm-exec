"""
固定分辨率 RealSense：彩色 + 对齐到彩色的深度 + 内参（不依赖 rsserver 其它模块）。
"""

from __future__ import annotations

import os
from typing import Any, Dict, Optional, Tuple

import numpy as np
import pyrealsense2 as rs


def _list_device_serials() -> list[str]:
    ctx = rs.context()
    devices = ctx.query_devices()
    serials: list[str] = []
    for d in devices:
        try:
            serials.append(d.get_info(rs.camera_info.serial_number))
        except RuntimeError:
            continue
    return serials


def resolve_serial(explicit: Optional[str] = None) -> str:
    """
    若设置环境变量 REALSENSE_SERIAL 则强制使用该序列号；
    否则取已连接设备按字典序第一台（与 rsserver/realsense_rgb_udp_depth 行为一致）。
    """
    env = os.environ.get("REALSENSE_SERIAL", "").strip()
    if explicit:
        env = explicit.strip()
    if env:
        available = set(_list_device_serials())
        if env not in available:
            raise RuntimeError(
                f"REALSENSE_SERIAL/serial={env!r} 不在当前设备列表: {sorted(available)}"
            )
        return env
    serials = sorted(_list_device_serials())
    if not serials:
        raise RuntimeError("未检测到 RealSense 设备")
    return serials[0]


def intrinsics_to_K_and_dist(color_intrinsics: Any) -> Tuple[np.ndarray, np.ndarray]:
    """pyrealsense2 intrinsics -> 3x3 K 与 (5,) dist（brown conrady）。"""
    fx, fy = float(color_intrinsics.fx), float(color_intrinsics.fy)
    cx, cy = float(color_intrinsics.ppx), float(color_intrinsics.ppy)
    K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    coeffs = [float(c) for c in color_intrinsics.coeffs]
    while len(coeffs) < 5:
        coeffs.append(0.0)
    dist = np.array(coeffs[:5], dtype=np.float64).reshape(5, 1)
    return K, dist


class RealSenseEye2Hand:
    """最短 pipeline：color + depth，深度对齐到彩色。"""

    def __init__(
        self,
        *,
        serial: Optional[str] = None,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
    ) -> None:
        self._serial = resolve_serial(serial)
        self._width = width
        self._height = height
        self._fps = fps
        self._pipeline = rs.pipeline()
        self._align = rs.align(rs.stream.color)
        self._profile: Optional[Any] = None
        self._depth_scale: float = 0.0

    @property
    def serial(self) -> str:
        return self._serial

    def start(self) -> None:
        cfg = rs.config()
        cfg.enable_device(self._serial)
        cfg.enable_stream(rs.stream.color, self._width, self._height, rs.format.bgr8, self._fps)
        cfg.enable_stream(rs.stream.depth, self._width, self._height, rs.format.z16, self._fps)
        self._profile = self._pipeline.start(cfg)
        dev = self._profile.get_device()
        depth_sensor = dev.first_depth_sensor()
        self._depth_scale = float(depth_sensor.get_depth_scale())

    def stop(self) -> None:
        try:
            self._pipeline.stop()
        except RuntimeError:
            pass
        self._profile = None

    def get_color_intrinsics(self) -> Any:
        assert self._profile is not None
        color_prof = self._profile.get_stream(rs.stream.color).as_video_stream_profile()
        return color_prof.get_intrinsics()

    def get_K_dist(self) -> Tuple[np.ndarray, np.ndarray]:
        return intrinsics_to_K_and_dist(self.get_color_intrinsics())

    def read_color_aligned_depth(self) -> Tuple[np.ndarray, np.ndarray]:
        """彩色 BGR + 对齐到彩色的深度 uint16（深度单位 × depth_scale = 米）。"""
        frames = self._pipeline.wait_for_frames()
        aligned = self._align.process(frames)
        depth_frame = aligned.get_depth_frame()
        color_frame = aligned.get_color_frame()
        if not depth_frame or not color_frame:
            raise RuntimeError("未获取到对齐帧")
        depth = np.asanyarray(depth_frame.get_data())
        color = np.asanyarray(color_frame.get_data())
        return color, depth

    @property
    def depth_scale(self) -> float:
        return self._depth_scale
