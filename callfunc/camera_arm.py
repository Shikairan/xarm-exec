"""
向后兼容：历史代码从 ``callfunc.camera_arm`` 导入的符号现由 ``Movement`` 提供。
"""

from .Movement import (
    DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    align_camera_to_pixel,
    align_view_by_translation,
    move_along_optical_axis,
)

__all__ = [
    "DEFAULT_T_CAM_ORIGIN_IN_TCP_MM",
    "align_camera_to_pixel",
    "align_view_by_translation",
    "move_along_optical_axis",
]
