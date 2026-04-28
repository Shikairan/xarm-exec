"""
相机 + 机械臂便捷封装：在 ``xarm_func`` 之上减少必填参数，并提供绑定 ``XArmAPI`` 的 ``ArmMotion`` 类。

**简单调用（三档）**

1. **位姿**：``move_to_pose(arm, x=..., y=..., ...)`` / ``ArmMotion.move_to_pose`` → 基座笛卡尔运动（封装 ``set_tcp_pose``）。
2. **像素坐标**（``set_plan_depth_camera`` 时复用 **单条** RealSense 流取深与内参，避免与 server 双 pipeline 冲突；未注册时 ``camera`` 内单帧开流）：``align_view_by_translation`` / ``align_camera_to_pixel``，或 ``ArmMotion`` 上等价方法。
3. **像素 + 深度 + RGB 内参**（不经过 RealSense 取流）：``align_pixel_depth_translate`` / ``align_pixel_depth_rotate``，或 ``ArmMotion`` 上等价方法。

其它：沿光轴 ``move_along_optical_axis``（未传 ``pipeline`` 时为**目标测距**闭环 mm，须 ``set_plan_depth_camera``；传入已 ``start()`` 的 ``pipeline`` 时为连续位移 + 深度阈值急停，阈值下限 100mm；开环固定位移请用 ``xarm_func.move_tcp_along_camera_optical_axis``）；回到固定待机位 ``back_to_start_pose``；回到初始位 ``return_to_initial_tcp_pose``（优先 ``callfunc/initial_tcp_pose.json``）；更底层请用 ``callfunc.xarm_func``。
"""

from __future__ import annotations

import json
import logging
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

from xarm.wrapper import XArmAPI

from . import xarm_func
from .plan_depth_camera import get_plan_depth_camera
from .xarm_func import (
    align_tcp_to_pixel,
    align_tcp_to_pixel_from_realsense,
    align_tcp_to_pixel_translate_only,
    align_tcp_to_pixel_translate_only_from_realsense,
    move_tcp_along_camera_optical_axis,
)

__all__ = [
    "ArmMotion",
    "BACK_TO_START_POSE_PARAMS",
    "DEFAULT_T_CAM_ORIGIN_IN_TCP_MM",
    "INITIAL_TCP_POSE_JSON",
    "move_to_pose",
    "back_to_start_pose",
    "return_to_initial_tcp_pose",
    "move_along_optical_axis",
    "align_view_by_translation",
    "align_camera_to_pixel",
    "align_pixel_depth_translate",
    "align_pixel_depth_rotate",
]

# ``back_to_start_pose`` 使用的固定 TCP 目标（关键字与 ``move_to_pose`` / ``set_tcp_pose`` 一致）；请按现场工作空间修改。
BACK_TO_START_POSE_PARAMS: Dict[str, Any] = {
    "x": 300.0,
    "y": 0.0,
    "z": 200.0,
    "roll": 180.0,
    "pitch": 0.0,
    "yaw": 0.0,
    "is_radian": False,
    "speed": 100.0,
    "wait": True,
}

# 默认：相机光心在 TCP 系下的平移 (mm)。眼在手上验证常用非零 tz，可按安装修改或调用时传入 ``t_cam_mm``。
DEFAULT_T_CAM_ORIGIN_IN_TCP_MM: Tuple[float, float, float] = (0.0, 0.0, 50.0)

# ``return_to_initial_tcp_pose`` 优先从此文件加载；不存在或解析失败时退回 ``xarm_func.RETURN_TO_INITIAL_TCP_POSE_PARAMS``。
INITIAL_TCP_POSE_JSON = Path(__file__).resolve().parent / "initial_tcp_pose.json"

_INITIAL_POSE_JSON_KEYS = frozenset(
    {
        "x",
        "y",
        "z",
        "roll",
        "pitch",
        "yaw",
        "radius",
        "speed",
        "mvacc",
        "mvtime",
        "relative",
        "is_radian",
        "wait",
        "timeout",
        "motion_type",
    }
)

_logger = logging.getLogger(__name__)


def _load_initial_tcp_pose_from_json() -> Optional[Dict[str, Any]]:
    if not INITIAL_TCP_POSE_JSON.is_file():
        return None
    try:
        with open(INITIAL_TCP_POSE_JSON, encoding="utf-8") as f:
            raw = json.load(f)
    except (OSError, json.JSONDecodeError) as e:
        _logger.warning("无法读取 %s: %s", INITIAL_TCP_POSE_JSON, e)
        return None
    if not isinstance(raw, dict):
        _logger.warning("%s 根类型须为 object", INITIAL_TCP_POSE_JSON)
        return None
    params = {k: v for k, v in raw.items() if k in _INITIAL_POSE_JSON_KEYS}
    if not params:
        _logger.warning("%s 中无有效 set_tcp_pose 字段，已忽略", INITIAL_TCP_POSE_JSON)
        return None
    return params


def move_to_pose(arm: XArmAPI, **kwargs: Any) -> int:
    """按基座笛卡尔位姿运动；未传的坐标/姿态分量由 SDK 沿用上次值。等价 ``xarm_func.set_tcp_pose``。"""
    return xarm_func.set_tcp_pose(arm, **kwargs)


def back_to_start_pose(arm: XArmAPI, **kwargs: Any) -> int:
    """运动到文件顶部 ``BACK_TO_START_POSE_PARAMS`` 规定的待机位；``**kwargs`` 覆盖其中任意项后再调用 ``move_to_pose``。"""
    params = dict(BACK_TO_START_POSE_PARAMS)
    params.update(kwargs)
    return move_to_pose(arm, **params)


def return_to_initial_tcp_pose(arm: XArmAPI, **kwargs: Any) -> int:
    """
    运动到 ``INITIAL_TCP_POSE_JSON``（``callfunc/initial_tcp_pose.json``）中的位姿；
    文件不存在或无效时退回 ``xarm_func.RETURN_TO_INITIAL_TCP_POSE_PARAMS``。
    编排侧 ``params`` 可为 ``{}``；``**kwargs`` 仅用于 Python 侧覆盖已加载/默认参数字典中的键。
    """
    loaded = _load_initial_tcp_pose_from_json()
    if loaded is not None:
        params = dict(loaded)
        params.update(kwargs)
        return move_to_pose(arm, **params)
    return xarm_func.return_to_initial_tcp_pose(arm, **kwargs)


def move_along_optical_axis(
    arm: XArmAPI,
    distance_mm: float,
    *,
    backward: bool = False,
    dry_run: bool = False,
    speed: Optional[float] = 50.0,
    pipeline: Any = None,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    沿相机光轴运动，TCP 姿态不变。有两种模式：

    - **未传入 ``pipeline``**（默认）：``distance_mm`` 为采样像素处**目标测距**（毫米），由 ``get_plan_depth_camera`` 的深度源读深闭环直至容差内。
      须先 ``set_plan_depth_camera`` 注册；未注册时返回非 0 及 ``control: "target_depth"``。
    - **传入 ``pipeline``**（已 ``start()`` 的 ``pyrealsense2.pipeline``）：**不依赖** ``plan_depth_camera``；单次长位移（``wait=False``）并行轮询对齐深度，
      当采样深度 ≤ 有效阈值时 ``emergency_stop()``，默认再自动清错并就绪（见 ``continuous_optical_depth_stop`` 的 ``recovery`` 与 ``enable_post_depth_recovery``）。
      有效停车阈值不低于 **100mm**（小于 100 的入参会提升为 100）。此为急停语义，请保守设置 ``speed`` / ``max_travel_mm``。

    开环、沿光轴**单次固定位移**（无深度停车）请直接用 ``xarm_func.move_tcp_along_camera_optical_axis``。

    目标闭环可选 ``u``/``v``、``step_mm``、``tolerance_mm``、``max_iterations`` 等见 ``xarm_func.move_tcp_along_camera_optical_axis_to_target_depth``。
    连续模式可选 ``max_travel_mm``、``poll_timeout_ms``、``max_poll_seconds``、``motion_settle_s``、``verbose``、
    ``recover_settle_s``、``enable_post_depth_recovery`` 等，见 ``continuous_optical_depth_stop``。
    """
    if pipeline is not None:
        from .continuous_optical_depth_stop import continuous_optical_depth_stop

        kw = dict(kwargs)
        kw.pop("step_mm", None)
        kw.pop("tolerance_mm", None)
        kw.pop("max_iterations", None)
        kw.pop("wait", None)

        u_raw = kw.pop("u", None)
        v_raw = kw.pop("v", None)
        u_i = None if u_raw is None else int(round(float(u_raw)))
        v_i = None if v_raw is None else int(round(float(v_raw)))

        max_travel_mm = float(kw.pop("max_travel_mm", 400.0))
        poll_timeout_ms = int(kw.pop("poll_timeout_ms", 500))
        loop_sleep_s = float(kw.pop("loop_sleep_s", 0.0))
        max_poll_seconds = float(kw.pop("max_poll_seconds", 120.0))
        motion_settle_s = float(kw.pop("motion_settle_s", 0.25))
        verbose = bool(kw.pop("verbose", True))
        recover_settle_s = float(kw.pop("recover_settle_s", 0.1))
        enable_post_depth_recovery = bool(kw.pop("enable_post_depth_recovery", True))
        R_cam_in_tcp = kw.pop("R_cam_in_tcp", None)
        pose_is_radian = kw.pop("pose_is_radian", None)

        return continuous_optical_depth_stop(
            arm,
            pipeline,
            distance_mm=float(distance_mm),
            speed=float(speed) if speed is not None else 50.0,
            max_travel_mm=max_travel_mm,
            backward=backward,
            dry_run=dry_run,
            u=u_i,
            v=v_i,
            pose_is_radian=pose_is_radian,
            R_cam_in_tcp=R_cam_in_tcp,
            poll_timeout_ms=poll_timeout_ms,
            loop_sleep_s=loop_sleep_s,
            max_poll_seconds=max_poll_seconds,
            motion_settle_s=motion_settle_s,
            verbose=verbose,
            recover_settle_s=recover_settle_s,
            enable_post_depth_recovery=enable_post_depth_recovery,
            **kw,
        )

    cam = get_plan_depth_camera()
    if cam is None:
        return -5, {
            "error": "未注册 plan_depth_camera；请先 set_plan_depth_camera(RealSenseRgbUdpDepth 实例) 或等效深度源",
            "control": "target_depth",
        }
    kw = dict(kwargs)
    u_raw = kw.pop("u", None)
    v_raw = kw.pop("v", None)
    u_i = None if u_raw is None else int(round(float(u_raw)))
    v_i = None if v_raw is None else int(round(float(v_raw)))
    step_mm = float(kw.pop("step_mm", 5.0))
    tolerance_mm = float(kw.pop("tolerance_mm", 2.0))
    max_iterations = int(kw.pop("max_iterations", 80))

    return xarm_func.move_tcp_along_camera_optical_axis_to_target_depth(
        arm,
        cam,
        float(distance_mm),
        backward=backward,
        dry_run=dry_run,
        speed=speed,
        wait=bool(kw.pop("wait", True)),
        u=u_i,
        v=v_i,
        step_mm=step_mm,
        tolerance_mm=tolerance_mm,
        max_iterations=max_iterations,
        **kw,
    )


def align_view_by_translation(
    arm: XArmAPI,
    x: float,
    y: float,
    *,
    t_cam_mm: Sequence[float] = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    speed: Optional[float] = 50.0,
    wait: bool = True,
    dry_run: bool = False,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **姿态不变**：仅平移末端，使图像 **(x,y)** 对应物点落在相机光轴上（投影到主点附近）。

    内部取对齐深度与彩色内参；同进程已 ``set_plan_depth_camera`` 时与 ``RealSenseRgbUdpDepth`` **同一条** pipeline，否则 ``camera.get_aligned_depth_and_intrinsics`` 单帧开流。默认手眼平移 ``DEFAULT_T_CAM_ORIGIN_IN_TCP_MM``，可用 ``t_cam_mm`` 覆盖。
    """
    return ArmMotion(arm, default_t_cam_mm=t_cam_mm).align_view_by_translation(
        x, y, speed=speed, wait=wait, dry_run=dry_run, **kwargs
    )


def align_camera_to_pixel(
    arm: XArmAPI,
    x: float,
    y: float,
    *,
    t_cam_mm: Sequence[float] = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    speed: Optional[float] = 50.0,
    wait: bool = True,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **旋转对准**：**TCP 位置不变**，仅调整姿态，使光轴指向 **(x,y)** 对应物点。

    与 ``align_view_by_translation``（平移、姿态不变）相反；按需二选一。

    内部取深与内参的 pipeline 规则同 ``align_view_by_translation``（有 ``plan_depth_camera`` 时复用单流）。默认手眼平移 ``DEFAULT_T_CAM_ORIGIN_IN_TCP_MM``，可通过 ``t_cam_mm=(tx,ty,tz)`` 覆盖。

    其它参数（``serial``、``width``/``height``、``R_cam_in_tcp`` 等）在**未**注册计划相机时传给 ``align_tcp_to_pixel_from_realsense`` 的独立开流；已注册时以注册机为准。
    """
    return ArmMotion(arm, default_t_cam_mm=t_cam_mm).align_camera_to_pixel(
        x, y, speed=speed, wait=wait, **kwargs
    )


def align_pixel_depth_translate(
    arm: XArmAPI,
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    *,
    t_cam_mm: Sequence[float] = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **像素 + 深度 + 内参**：姿态不变，仅平移使 (u,v) 物点落在光轴上；深度与内参由调用方提供（不经 RealSense 取流）。
    """
    return ArmMotion(arm, default_t_cam_mm=t_cam_mm).align_pixel_depth_translate(
        u, v, depth, rgb_intrinsics, **kwargs
    )


def align_pixel_depth_rotate(
    arm: XArmAPI,
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    *,
    t_cam_mm: Sequence[float] = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **像素 + 深度 + 内参**：TCP 位置不变，改姿态使光轴指向 (u,v) 物点；深度与内参由调用方提供。
    """
    return ArmMotion(arm, default_t_cam_mm=t_cam_mm).align_pixel_depth_rotate(
        u, v, depth, rgb_intrinsics, **kwargs
    )


class ArmMotion:
    """绑定一台机械臂，统一暴露 ``xarm_func`` 中的运动接口与 ``Movement`` 便捷方法。"""

    def __init__(
        self,
        arm: XArmAPI,
        *,
        default_t_cam_mm: Sequence[float] = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    ) -> None:
        self._arm = arm
        self._default_t_cam_mm: Sequence[float] = tuple(float(x) for x in default_t_cam_mm)

    @property
    def arm(self) -> XArmAPI:
        return self._arm

    @property
    def default_t_cam_mm(self) -> Tuple[float, ...]:
        return tuple(self._default_t_cam_mm)

    def move_to_pose(self, **kwargs: Any) -> int:
        """基座笛卡尔运动；等价 ``set_tcp_pose``。"""
        return xarm_func.set_tcp_pose(self._arm, **kwargs)

    def back_to_start_pose(self, **kwargs: Any) -> int:
        """同模块级 ``back_to_start_pose``，使用 ``BACK_TO_START_POSE_PARAMS``；``**kwargs`` 可覆盖默认项。"""
        return back_to_start_pose(self._arm, **kwargs)

    def return_to_initial_tcp_pose(self, **kwargs: Any) -> int:
        """同模块级 ``return_to_initial_tcp_pose``；位姿优先来自 ``INITIAL_TCP_POSE_JSON``。"""
        return return_to_initial_tcp_pose(self._arm, **kwargs)

    def get_tcp_pose(
        self,
        is_radian: Optional[bool] = None,
    ) -> Tuple[int, List[float]]:
        return xarm_func.get_tcp_pose(self._arm, is_radian=is_radian)

    def set_tcp_pose(self, **kwargs: Any) -> int:
        return xarm_func.set_tcp_pose(self._arm, **kwargs)

    def pixel_to_base_live(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.pixel_to_base_live(self._arm, *args, **kwargs)

    def move_tcp_along_camera_optical_axis(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.move_tcp_along_camera_optical_axis(self._arm, *args, **kwargs)

    def align_tcp_to_pixel(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.align_tcp_to_pixel(self._arm, *args, **kwargs)

    def align_tcp_to_pixel_translate_only(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.align_tcp_to_pixel_translate_only(self._arm, *args, **kwargs)

    def align_tcp_to_pixel_from_realsense(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.align_tcp_to_pixel_from_realsense(self._arm, *args, **kwargs)

    def align_tcp_to_pixel_translate_only_from_realsense(self, *args: Any, **kwargs: Any) -> Tuple[int, Dict[str, Any]]:
        return xarm_func.align_tcp_to_pixel_translate_only_from_realsense(self._arm, *args, **kwargs)

    def move_along_optical_axis(
        self,
        distance_mm: float,
        *,
        backward: bool = False,
        dry_run: bool = False,
        speed: Optional[float] = 50.0,
        pipeline: Any = None,
        **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any]]:
        return move_along_optical_axis(
            self._arm,
            float(distance_mm),
            backward=backward,
            dry_run=dry_run,
            speed=speed,
            pipeline=pipeline,
            **kwargs,
        )

    def align_view_by_translation(
        self,
        x: float,
        y: float,
        *,
        t_cam_mm: Optional[Sequence[float]] = None,
        speed: Optional[float] = 50.0,
        wait: bool = True,
        dry_run: bool = False,
        **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any]]:
        t = self._default_t_cam_mm if t_cam_mm is None else t_cam_mm
        return align_tcp_to_pixel_translate_only_from_realsense(
            self._arm,
            int(round(x)),
            int(round(y)),
            t,
            speed=speed,
            wait=wait,
            dry_run=dry_run,
            **kwargs,
        )

    def align_camera_to_pixel(
        self,
        x: float,
        y: float,
        *,
        t_cam_mm: Optional[Sequence[float]] = None,
        speed: Optional[float] = 50.0,
        wait: bool = True,
        **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any]]:
        t = self._default_t_cam_mm if t_cam_mm is None else t_cam_mm
        return align_tcp_to_pixel_from_realsense(
            self._arm,
            int(round(x)),
            int(round(y)),
            t,
            speed=speed,
            wait=wait,
            **kwargs,
        )

    def align_pixel_depth_translate(
        self,
        u: float,
        v: float,
        depth: float,
        rgb_intrinsics: Dict[str, Any],
        *,
        t_cam_mm: Optional[Sequence[float]] = None,
        **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any]]:
        t = self._default_t_cam_mm if t_cam_mm is None else t_cam_mm
        return align_tcp_to_pixel_translate_only(
            self._arm,
            float(u),
            float(v),
            float(depth),
            rgb_intrinsics,
            t,
            **kwargs,
        )

    def align_pixel_depth_rotate(
        self,
        u: float,
        v: float,
        depth: float,
        rgb_intrinsics: Dict[str, Any],
        *,
        t_cam_mm: Optional[Sequence[float]] = None,
        **kwargs: Any,
    ) -> Tuple[int, Dict[str, Any]]:
        t = self._default_t_cam_mm if t_cam_mm is None else t_cam_mm
        return align_tcp_to_pixel(
            self._arm,
            float(u),
            float(v),
            float(depth),
            rgb_intrinsics,
            t,
            **kwargs,
        )
