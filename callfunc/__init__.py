"""callfunc：RealSense、xArm 与眼在手上几何工具。"""

__all__ = [
    "ArmMotion",
    "BACK_TO_START_POSE_PARAMS",
    "DEFAULT_T_CAM_ORIGIN_IN_TCP_MM",
    "align_camera_to_pixel",
    "align_pixel_depth_rotate",
    "align_pixel_depth_translate",
    "align_view_by_translation",
    "back_to_start_pose",
    "move_along_optical_axis",
    "move_to_pose",
]


def __getattr__(name: str):
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    from . import Movement

    return getattr(Movement, name)
