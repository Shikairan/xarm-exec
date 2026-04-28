"""
与 ``plan_depth_camera.get_plan_depth_camera`` 配合：从已注册的 **单 pipeline** 源（如
``RealSenseRgbUdpDepth``）读取对齐到彩色的深度与彩色内参，不另开 ``rs.pipeline``。

深度缓存须与 ``get_color_intrinsics`` 分辨率一致（由 rsserver 在采集侧 ``align`` 到 color 保证）。
"""

from __future__ import annotations

import time
from typing import Any, Dict, Tuple

import numpy as np

__all__ = ["sample_depth_m_and_rgb_intrinsics_from_plan_camera"]


def _median_depth_m_at_pixel(
    depth: np.ndarray,
    ui: int,
    vi: int,
    scale: float,
    *,
    half: int = 1,
) -> Tuple[int, float, str]:
    """同 ``xarm_func._median_depth_mm_at_pixel`` 算法，返回深度为**米**。"""
    if depth.ndim != 2:
        return -1, 0.0, "depth frame must be 2d"
    h, w = int(depth.shape[0]), int(depth.shape[1])
    ui = max(0, min(w - 1, int(ui)))
    vi = max(0, min(h - 1, int(vi)))
    y0, y1 = max(0, vi - half), min(h, vi + half + 1)
    x0, x1 = max(0, ui - half), min(w, ui + half + 1)
    patch = np.asarray(depth[y0:y1, x0:x1], dtype=np.float64)
    valid = patch > 0
    if not np.any(valid):
        return -3, 0.0, "invalid depth at pixel"
    vals_m = patch[valid] * float(scale)
    depth_m = float(np.median(vals_m))
    return 0, depth_m, ""


def _poll_depth_frame(
    cam: Any,
    *,
    max_attempts: int = 30,
    sleep_s: float = 0.02,
) -> Any:
    for _ in range(int(max_attempts)):
        f = cam.get_depth_frame()
        if f is not None:
            return f
        time.sleep(float(sleep_s))
    return None


def sample_depth_m_and_rgb_intrinsics_from_plan_camera(
    cam: Any,
    u: int,
    v: int,
    *,
    half: int = 1,
) -> Tuple[int, Dict[str, Any]]:
    """
    从已注册机取一帧**对齐彩色**的深图，在 (u,v) 邻域取深度中值（米）与彩色内参。

    成功：``(0, {"depth_m", "rgb", "color_width", "color_height"})``。
    失败码与 ``camera.get_aligned_depth_and_intrinsics`` 习惯一致：-1 无帧/无内参，-3 无效深度，-4 像素越界。
    """
    intr = cam.get_color_intrinsics()
    if intr is None or not isinstance(intr, dict):
        return -1, {"error": "no color intrinsics"}

    cw = int(intr.get("width", 0))
    ch = int(intr.get("height", 0))
    if cw <= 0 or ch <= 0:
        return -1, {"error": "invalid color intrinsics dimensions"}

    ui, vi = int(u), int(v)
    if ui < 0 or vi < 0 or ui >= cw or vi >= ch:
        return -4, {
            "error": (
                "像素 (u,v) 超出当前彩色流范围；须为 0 起始坐标，"
                f"满足 0<=u<{cw}、0<=v<{ch}（当前 u={ui}, v={vi}）"
            ),
            "color_width": cw,
            "color_height": ch,
            "u": ui,
            "v": vi,
        }

    frame = _poll_depth_frame(cam)
    if frame is None:
        return -1, {"error": "no depth frame"}

    h, w = int(frame.shape[0]), int(frame.shape[1])
    if w != cw or h != ch:
        return -1, {
            "error": f"深图尺寸 {w}x{h} 与彩色内参 {cw}x{ch} 不一致（请确认已对齐到 color 流）",
            "color_width": cw,
            "color_height": ch,
            "depth_shape": [h, w],
        }

    scale = float(cam.get_depth_scale())
    dc, depth_m, err = _median_depth_m_at_pixel(np.asarray(frame), ui, vi, scale, half=half)
    if dc != 0:
        return dc, {
            "error": err,
            "depth_m": float(depth_m),
            "u": ui,
            "v": vi,
        }

    return 0, {
        "depth_m": float(depth_m),
        "rgb": dict(intr),
        "color_width": cw,
        "color_height": ch,
    }
