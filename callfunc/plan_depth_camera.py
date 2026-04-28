"""
为 ``run_tcp_pose_plan`` / ``Movement.move_along_optical_axis`` 提供可选的进程内深度相机引用。

典型用法：``server/main.py`` 在 ``RealSenseRgbUdpDepth.start()`` 成功后 ``set_plan_depth_camera(cam)``，
在 ``cam.stop()`` 前 ``clear_plan_depth_camera()``。未注册时 ``move_along_optical_axis`` 会失败（需先注册深度源）。
"""

from __future__ import annotations

import threading
from typing import Any, Dict, Optional, Protocol, runtime_checkable

__all__ = [
    "PlanDepthCameraProtocol",
    "set_plan_depth_camera",
    "get_plan_depth_camera",
    "clear_plan_depth_camera",
]


@runtime_checkable
class PlanDepthCameraProtocol(Protocol):
    """与 ``rsserver.realsense_rgb_udp_depth.RealSenseRgbUdpDepth`` 兼容的最小接口。"""

    def get_depth_frame(self) -> Any:
        """非阻塞返回最新深度图拷贝 ``numpy.ndarray`` 或尚无数据时 ``None``。"""
        ...

    def get_depth_blocking(self) -> Any:
        """阻塞至新一帧深度；``numpy.ndarray`` 或 ``None``。沿光轴闭环仅使用 ``get_depth_frame``。"""
        ...

    def get_depth_scale(self) -> float:
        """深度原始值到米的换算（米/单位）。"""
        ...

    def get_color_intrinsics(self) -> Optional[Dict[str, Any]]:
        """含 ``width``/``height`` 等，用于默认采样像素；可为 ``None``。"""
        ...


_lock = threading.Lock()
_cam: Optional[Any] = None


def set_plan_depth_camera(cam: Optional[Any]) -> None:
    """注册或替换当前计划可用的深度源；传 ``None`` 等价于清除。"""
    global _cam
    with _lock:
        _cam = cam


def get_plan_depth_camera() -> Optional[Any]:
    """返回已注册的相机实例；未注册时为 ``None``。"""
    with _lock:
        return _cam


def clear_plan_depth_camera() -> None:
    """清除注册（通常在相机关闭前调用）。"""
    set_plan_depth_camera(None)
