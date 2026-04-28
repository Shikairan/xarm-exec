"""
RealSense：RGB 经 UDP（MPEG-TS/H.264）推流，同时在同一进程内提供深度 numpy 访问。

依赖：pyrealsense2、numpy、系统 ffmpeg（可执行文件名为 ffmpeg）。

UDP 地址格式与 ffmpeg 一致，例如 ``udp://192.168.1.193:18080/``（建议保留末尾 ``/``）。

多相机时可在运行前设置环境变量 ``REALSENSE_SERIAL`` 指定序列号；未设置时在已连接设备中按
serial 字典序取第一台，避免枚举顺序抖动。

最小示例（将 ``rsserver`` 目录加入 ``sys.path``，或在该目录下运行）::

    from realsense_rgb_udp_depth import RealSenseRgbUdpDepth

    with RealSenseRgbUdpDepth("udp://192.168.1.193:18080/") as cam:
        intr = cam.get_intrinsics()
        print(intr["color"]["fx"], intr["depth"]["fx"])
        # ``get_depth_frame`` / ``get_depth_blocking`` 为对齐到**彩色**坐标系的深度，与 (u,v) 彩色像素一致
        depth = cam.get_depth_blocking()
        if depth is not None:
            print(depth.shape, depth[depth.shape[0] // 2, depth.shape[1] // 2])
"""

from __future__ import annotations

import os
import subprocess
import threading
from typing import Any, Dict, Optional

import numpy as np
import pyrealsense2 as rs

_WIDTH = 1280
_HEIGHT = 720
_FPS = 30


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


def _resolve_serial() -> Optional[str]:
    env = os.environ.get("REALSENSE_SERIAL", "").strip()
    if env:
        available = set(_list_device_serials())
        if env not in available:
            raise RuntimeError(
                f"REALSENSE_SERIAL={env!r} 不在当前设备列表中: {sorted(available)}"
            )
        return env
    serials = sorted(_list_device_serials())
    if not serials:
        raise RuntimeError("未检测到 RealSense 设备（请连接相机并检查驱动）")
    return serials[0]


def _intrinsics_to_dict(intr: Any) -> Dict[str, Any]:
    """将 pyrealsense2 intrinsics 转为可序列化 dict，便于外部代码使用。"""
    model = intr.model
    model_name = model.name if hasattr(model, "name") else str(model)
    return {
        "width": intr.width,
        "height": intr.height,
        "fx": intr.fx,
        "fy": intr.fy,
        "ppx": intr.ppx,
        "ppy": intr.ppy,
        "model": model_name,
        "coeffs": [float(c) for c in intr.coeffs],
    }


class RealSenseRgbUdpDepth:
    """自动选设备，RGB UDP 推流 + 深度读取（单采集线程）。

    单台 RealSense 上 **彩色传感器** 与 **深度传感器** 的内参在 ``start()`` 启动 pipeline 后读取并缓存，
    供 ``get_intrinsics`` / ``get_color_intrinsics`` / ``get_depth_intrinsics`` 取用。
    """

    def __init__(self, udp_destination: str) -> None:
        if not udp_destination or not udp_destination.startswith("udp://"):
            raise ValueError("udp_destination 应为 udp:// 开头的 ffmpeg 输出地址")
        self._udp = udp_destination
        self._pipeline = rs.pipeline()
        self._serial: Optional[str] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._ffmpeg: Optional[subprocess.Popen] = None
        self._depth_scale: float = 0.0
        self._latest_depth: Optional[np.ndarray] = None
        self._depth_seq = 0
        self._cond = threading.Condition()
        self._lock = threading.Lock()
        # 与当前 pipeline 分辨率一致的 color / depth 内参（在 start() 成功启动 pipeline 后写入）
        self._color_intrinsics: Optional[Dict[str, Any]] = None
        self._depth_intrinsics: Optional[Dict[str, Any]] = None
        # 将深度对齐到彩色流，使缓存深度与 get_color_intrinsics 像素格一致
        self._align: Any = None

    def __enter__(self) -> "RealSenseRgbUdpDepth":
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()

    def start(self) -> None:
        if self._running:
            return
        with self._cond:
            self._latest_depth = None
            self._depth_seq = 0
        self._serial = _resolve_serial()
        cfg = rs.config()
        if self._serial:
            cfg.enable_device(self._serial)
        cfg.enable_stream(rs.stream.color, _WIDTH, _HEIGHT, rs.format.bgr8, _FPS)
        cfg.enable_stream(rs.stream.depth, _WIDTH, _HEIGHT, rs.format.z16, _FPS)
        profile = self._pipeline.start(cfg)
        color_prof = profile.get_stream(rs.stream.color).as_video_stream_profile()
        depth_prof = profile.get_stream(rs.stream.depth).as_video_stream_profile()
        self._color_intrinsics = _intrinsics_to_dict(color_prof.get_intrinsics())
        self._depth_intrinsics = _intrinsics_to_dict(depth_prof.get_intrinsics())

        dev = profile.get_device()
        depth_sensor = dev.first_depth_sensor()
        self._depth_scale = float(depth_sensor.get_depth_scale())
        self._align = rs.align(rs.stream.color)

        self._ffmpeg = subprocess.Popen(
            [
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
                self._udp,
            ],
            stdin=subprocess.PIPE,
        )
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, name="rs-capture", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=10.0)
            self._thread = None
        if self._ffmpeg is not None:
            try:
                if self._ffmpeg.stdin:
                    self._ffmpeg.stdin.close()
            except BrokenPipeError:
                pass
            try:
                self._ffmpeg.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                self._ffmpeg.kill()
            self._ffmpeg = None
        try:
            self._pipeline.stop()
        except RuntimeError:
            pass
        with self._cond:
            self._latest_depth = None
            self._cond.notify_all()
        self._color_intrinsics = None
        self._depth_intrinsics = None
        self._align = None

    def close(self) -> None:
        self.stop()

    @property
    def pipeline(self) -> Any:
        """已 ``start()`` 的 ``pyrealsense2.pipeline``；供 ``Movement.move_along_optical_axis(..., pipeline=...)`` 等与采集线程共享同一设备时使用。"""
        return self._pipeline

    def get_depth_scale(self) -> float:
        """深度单位换算到米（米/深度单位）。"""
        return self._depth_scale

    def get_color_intrinsics(self) -> Optional[Dict[str, Any]]:
        """当前彩色光流分辨率下的内参字典；未成功 ``start()`` 前为 ``None``。返回浅拷贝顶层，内层数值为不可变使用场景可自行再拷贝。"""
        if self._color_intrinsics is None:
            return None
        return dict(self._color_intrinsics)

    def get_depth_intrinsics(self) -> Optional[Dict[str, Any]]:
        """当前深度流分辨率下的内参字典；未成功 ``start()`` 前为 ``None``。"""
        if self._depth_intrinsics is None:
            return None
        return dict(self._depth_intrinsics)

    def get_intrinsics(self) -> Optional[Dict[str, Dict[str, Any]]]:
        """同时返回彩色与深度内参 ``{"color": {...}, "depth": {...}}``；未启动时为 ``None``。"""
        if self._color_intrinsics is None or self._depth_intrinsics is None:
            return None
        return {"color": dict(self._color_intrinsics), "depth": dict(self._depth_intrinsics)}

    def get_depth_frame(self) -> Optional[np.ndarray]:
        """非阻塞返回最新**对齐到彩色**后的深度 z16 数组拷贝，与 ``get_color_intrinsics`` 分辨率一致；尚无数据时返回 None。"""
        with self._lock:
            if self._latest_depth is None:
                return None
            return self._latest_depth.copy()

    def get_depth_blocking(self) -> Optional[np.ndarray]:
        """阻塞直到采集线程收到新一帧**对齐到彩色**后的深度，返回拷贝。"""
        with self._cond:
            if not self._running:
                if self._latest_depth is not None:
                    return self._latest_depth.copy()
                return None
            target = self._depth_seq + 1
            while self._running and self._depth_seq < target:
                self._cond.wait(timeout=1.0)
            if self._latest_depth is None:
                return None
            return self._latest_depth.copy()

    def _capture_loop(self) -> None:
        assert self._ffmpeg is not None
        assert self._align is not None
        while self._running:
            try:
                frames = self._pipeline.wait_for_frames(timeout_ms=5000)
            except RuntimeError:
                continue
            color = frames.get_color_frame()
            if color and self._ffmpeg.stdin:
                img = np.asanyarray(color.get_data())
                try:
                    self._ffmpeg.stdin.write(img.tobytes())
                except BrokenPipeError:
                    break
            aligned = self._align.process(frames)
            depth = aligned.get_depth_frame()
            if depth:
                arr = np.asanyarray(depth.get_data()).copy()
                with self._lock:
                    self._latest_depth = arr
                with self._cond:
                    self._depth_seq += 1
                    self._cond.notify_all()
