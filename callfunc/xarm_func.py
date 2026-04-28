"""
封装 xArm-Python-SDK 的笛卡尔接口：get_position / set_position。

需已安装 xarm 包（通常对 xArm-Python-SDK 执行 pip install -e .）。

使用前请先将机械臂上电、连接同一网络，并按官方流程 motion_enable、set_mode、set_state。

``pixel_to_base_live`` 依赖 ``vision_geometry.pixel_to_base``：眼在手上简化链路，平移 ``t_cam_origin_in_tcp_mm`` 需实测或标定，见该模块注释。
"""

from __future__ import annotations

import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from xarm.wrapper import XArmAPI

from .vision_geometry import (
    camera_optical_axis_unit_in_base,
    pixel_to_base,
    tcp_pose_align_camera_z_to_target_in_base_mm,
    tcp_pose_translate_to_center_pixel_in_base_mm,
)

__all__ = [
    "XArmAPI",
    "get_tcp_pose",
    "set_tcp_pose",
    "RETURN_TO_INITIAL_TCP_POSE_PARAMS",
    "return_to_initial_tcp_pose",
    "pixel_to_base_live",
    "move_tcp_along_camera_optical_axis",
    "move_tcp_along_camera_optical_axis_to_target_depth",
    "align_tcp_to_pixel",
    "align_tcp_to_pixel_from_realsense",
    "align_tcp_to_pixel_translate_only",
    "align_tcp_to_pixel_translate_only_from_realsense",
]


def get_tcp_pose(
    arm: XArmAPI,
    is_radian: Optional[bool] = None,
) -> Tuple[int, List[float]]:
    """
    读取当前末端（TCP）在基座坐标系下的笛卡尔位姿（封装 XArmAPI.get_position）。

    :param arm: 已连接的 XArmAPI 实例
    :param is_radian: roll/pitch/yaw 是否以弧度返回；默认与 arm.default_is_radian 一致
    :return: (code, pose)。code==0 时 pose 为 [x(mm), y, z, roll, pitch, yaw]
    """
    return arm.get_position(is_radian=is_radian)


def set_tcp_pose(
    arm: XArmAPI,
    x: Optional[float] = None,
    y: Optional[float] = None,
    z: Optional[float] = None,
    roll: Optional[float] = None,
    pitch: Optional[float] = None,
    yaw: Optional[float] = None,
    radius: Optional[float] = None,
    speed: Optional[float] = None,
    mvacc: Optional[float] = None,
    mvtime: Optional[float] = None,
    relative: bool = False,
    is_radian: Optional[bool] = None,
    wait: bool = False,
    timeout: Optional[float] = None,
    **kwargs: Any,
) -> int:
    """
    在基座坐标系下运动到指定笛卡尔位姿（封装 XArmAPI.set_position）。

    x/y/z 单位为 mm；未显式传入的坐标或姿态分量使用 SDK 内部的 last_used_position。

    :param kwargs: 可传入 motion_type 等，与官方 XArmAPI.set_position 一致
    :return: API 返回码；详见 xArm-Python-SDK/doc/api/xarm_api_code.md
    """
    return arm.set_position(
        x=x,
        y=y,
        z=z,
        roll=roll,
        pitch=pitch,
        yaw=yaw,
        radius=radius,
        speed=speed,
        mvacc=mvacc,
        mvtime=mvtime,
        relative=relative,
        is_radian=is_radian,
        wait=wait,
        timeout=timeout,
        **kwargs,
    )


# 编排 JSON 中 ``return_to_initial_tcp_pose`` 的 ``params`` 应为空；现场改初始位请改此字典。
RETURN_TO_INITIAL_TCP_POSE_PARAMS: Dict[str, Any] = {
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


def return_to_initial_tcp_pose(arm: XArmAPI, **kwargs: Any) -> int:
    """
    回归到本模块 **``RETURN_TO_INITIAL_TCP_POSE_PARAMS``** 规定的初始/安全笛卡尔位姿（基座系）。

    编排侧不传参：``run_tcp_pose_plan`` 中该步 ``params`` 写 ``{}`` 即可。
    若 Python 调用传入 ``**kwargs``，则与 ``back_to_start_pose`` 类似，仅覆盖常量中的同名键。
    """
    params = dict(RETURN_TO_INITIAL_TCP_POSE_PARAMS)
    params.update(kwargs)
    return set_tcp_pose(arm, **params)


def pixel_to_base_live(
    arm: XArmAPI,
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    pose_is_radian: Optional[bool] = None,
    depth_unit: str = "mm",
    R_cam_in_tcp: Optional[Any] = None,
) -> Tuple[int, Dict[str, Any]]:
    """
    调用 ``get_tcp_pose`` 获取当前 TCP，再 ``pixel_to_base`` 得到基座系下的点。

    ``pose_is_radian`` 默认与 ``arm.default_is_radian`` 一致，须与读位姿时单位一致。
    """
    pr = arm.default_is_radian if pose_is_radian is None else pose_is_radian
    code, pose = get_tcp_pose(arm, is_radian=pr)
    if code != 0:
        return code, {"error": "get_tcp_pose failed", "arm_code": code}
    return pixel_to_base(
        u,
        v,
        depth,
        rgb_intrinsics,
        pose,
        t_cam_origin_in_tcp_mm,
        tcp_pose_is_radian=bool(pr),
        depth_unit=depth_unit,
        R_cam_in_tcp=R_cam_in_tcp,
    )


def move_tcp_along_camera_optical_axis(
    arm: XArmAPI,
    distance_mm: float,
    *,
    backward: bool = False,
    R_cam_in_tcp: Optional[Any] = None,
    pose_is_radian: Optional[bool] = None,
    speed: Optional[float] = None,
    wait: bool = True,
    dry_run: bool = False,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    保持 TCP 姿态不变，仅沿相机光轴（相机系 +Z，经 ``R_cam_in_tcp``）在基座系下平移 ``distance_mm`` 毫米。

    ``backward=True`` 时沿光轴反向平移。``dry_run=True`` 只计算目标位姿，不调用 ``set_position``。
    """
    pr = arm.default_is_radian if pose_is_radian is None else pose_is_radian
    code, pose = get_tcp_pose(arm, is_radian=pr)
    if code != 0:
        return code, {"error": "get_tcp_pose failed", "arm_code": code}

    R_ct = None if R_cam_in_tcp is None else np.asarray(R_cam_in_tcp, dtype=np.float64).reshape(3, 3)
    u = camera_optical_axis_unit_in_base(pose, tcp_pose_is_radian=bool(pr), R_cam_in_tcp=R_ct)
    step = float(distance_mm)
    if backward:
        step = -step
    delta = u * step
    x, y, z = float(pose[0]), float(pose[1]), float(pose[2])
    nx = x + float(delta[0])
    ny = y + float(delta[1])
    nz = z + float(delta[2])
    roll, pitch, yaw = float(pose[3]), float(pose[4]), float(pose[5])
    target_pose: List[float] = [nx, ny, nz, roll, pitch, yaw]

    out: Dict[str, Any] = {
        "before_pose": list(pose),
        "target_pose": target_pose,
        "direction_unit_base": np.asarray(u, dtype=np.float64).tolist(),
        "delta_mm": [float(delta[0]), float(delta[1]), float(delta[2])],
    }
    if dry_run:
        out["move_code"] = None
        out["dry_run"] = True
        return 0, out

    rcx = set_tcp_pose(
        arm,
        x=nx,
        y=ny,
        z=nz,
        roll=roll,
        pitch=pitch,
        yaw=yaw,
        is_radian=pr,
        speed=speed,
        wait=wait,
        **kwargs,
    )
    out["move_code"] = rcx
    out["dry_run"] = False
    return (0 if rcx == 0 else rcx), out


def _median_depth_mm_at_pixel(
    depth: np.ndarray,
    ui: int,
    vi: int,
    scale: float,
    *,
    half: int = 1,
) -> Tuple[int, float, str]:
    """返回 (0, depth_mm, \"\") 或 (错误码, 0.0, 说明)。``scale`` 为米/原始深度单位。"""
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
    depth_mm = float(np.median(vals_m)) * 1000.0
    return 0, depth_mm, ""


def _poll_depth_frame(
    cam: Any,
    *,
    max_attempts: int = 30,
    sleep_s: float = 0.02,
) -> Any:
    """
    使用 ``cam.get_depth_frame()`` 非阻塞取最新深帧；为 ``None`` 时短重试，避免启动瞬间无首帧。
    """
    for _ in range(int(max_attempts)):
        f = cam.get_depth_frame()
        if f is not None:
            return f
        time.sleep(float(sleep_s))
    return None


def move_tcp_along_camera_optical_axis_to_target_depth(
    arm: XArmAPI,
    cam: Any,
    target_depth_mm: float,
    *,
    backward: bool = False,
    dry_run: bool = False,
    speed: Optional[float] = None,
    wait: bool = True,
    u: Optional[int] = None,
    v: Optional[int] = None,
    step_mm: float = 5.0,
    tolerance_mm: float = 2.0,
    max_iterations: int = 80,
    R_cam_in_tcp: Optional[Any] = None,
    pose_is_radian: Optional[bool] = None,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    在已注册的深度源（如 ``RealSenseRgbUdpDepth``）下，沿相机光轴闭环运动，使采样像素处测得深度接近 ``target_depth_mm``（毫米）。

    与 ``move_tcp_along_camera_optical_axis`` 的单次位移不同：本函数反复读深度并小步 ``set_tcp_pose``，直到
    ``abs(depth_mm - target_depth_mm) <= tolerance_mm`` 或达到 ``max_iterations``。

    深度图通过 ``cam.get_depth_frame()`` 取**最新一帧**（非阻塞；内部对 ``None`` 做短重试），与单独启动 ``rs.pipeline`` 无关。

    ``dry_run=True`` 时只读一帧深度并返回当前读数与目标差，不运动。``backward`` 保留参数位，当前闭环方向由深度误差自动决定。
    """
    _ = backward
    scale = float(cam.get_depth_scale())
    intr = cam.get_color_intrinsics()

    frame = _poll_depth_frame(cam)
    if frame is None:
        return -1, {"error": "no depth frame", "control": "target_depth"}

    h, w = int(frame.shape[0]), int(frame.shape[1])
    if u is None or v is None:
        if isinstance(intr, dict) and intr.get("width") and intr.get("height"):
            ui = int(intr["width"]) // 2
            vi = int(intr["height"]) // 2
        else:
            ui, vi = w // 2, h // 2
    else:
        ui, vi = int(u), int(v)

    dc, depth_mm, err = _median_depth_mm_at_pixel(np.asarray(frame), ui, vi, scale)
    if dc != 0:
        return dc, {"error": err, "depth_m": depth_mm / 1000.0 if depth_mm else 0.0, "control": "target_depth"}

    tgt = float(target_depth_mm)
    tol = float(tolerance_mm)
    step_max = float(step_mm)
    trace: List[Dict[str, Any]] = []

    if dry_run:
        return 0, {
            "dry_run": True,
            "current_depth_mm": depth_mm,
            "target_depth_mm": tgt,
            "delta_mm": depth_mm - tgt,
            "pixel": [ui, vi],
            "control": "target_depth",
        }

    for it in range(int(max_iterations)):
        fb = _poll_depth_frame(cam)
        if fb is None:
            return -1, {"error": "no depth frame", "iterations": trace, "control": "target_depth"}
        dc, depth_mm, err = _median_depth_mm_at_pixel(np.asarray(fb), ui, vi, scale)
        if dc != 0:
            return dc, {"error": err, "iterations": trace, "control": "target_depth"}
        if abs(depth_mm - tgt) <= tol:
            return 0, {
                "final_depth_mm": depth_mm,
                "target_depth_mm": tgt,
                "iterations": trace,
                "iteration_count": it,
                "pixel": [ui, vi],
                "control": "target_depth",
            }

        if depth_mm > tgt + tol:
            gap = depth_mm - tgt
            move_dist = min(step_max, max(gap - tol * 0.5, 0.3))
            use_backward = False
        else:
            gap = tgt - depth_mm
            move_dist = min(step_max, max(gap - tol * 0.5, 0.3))
            use_backward = True

        rcx, step_out = move_tcp_along_camera_optical_axis(
            arm,
            move_dist,
            backward=use_backward,
            R_cam_in_tcp=R_cam_in_tcp,
            pose_is_radian=pose_is_radian,
            speed=speed,
            wait=wait,
            dry_run=False,
            **kwargs,
        )
        trace.append(
            {
                "i": it,
                "depth_before_mm": depth_mm,
                "step_mm": move_dist,
                "backward": use_backward,
                "move": step_out,
                "arm_code": rcx,
            }
        )
        if rcx != 0:
            return int(rcx), {
                "error": "move_tcp_along_camera_optical_axis failed",
                "arm_code": rcx,
                "iterations": trace,
                "control": "target_depth",
            }

    fb_last = _poll_depth_frame(cam)
    if fb_last is not None:
        dc_l, depth_last, _ = _median_depth_mm_at_pixel(np.asarray(fb_last), ui, vi, scale)
        last_mm = depth_last if dc_l == 0 else None
    else:
        last_mm = None
    return -4, {
        "error": "max_iterations exceeded",
        "last_depth_mm": last_mm,
        "target_depth_mm": tgt,
        "iterations": trace,
        "control": "target_depth",
    }


def align_tcp_to_pixel(
    arm: XArmAPI,
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    pose_is_radian: Optional[bool] = None,
    depth_unit: str = "mm",
    R_cam_in_tcp: Optional[Any] = None,
    world_up: Optional[Any] = None,
    speed: Optional[float] = None,
    wait: bool = True,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **旋转对准**：TCP **位置不变**，仅调整 **RPY**，使相机光轴指向 (u,v) 对应物点。

    与 ``align_tcp_to_pixel_translate_only``（**姿态不变、仅平移**）二选一。

    须使用 **对齐到彩色图** 的深度与 RGB 内参；``t_cam_origin_in_tcp_mm``、``R_cam_in_tcp`` 须与安装一致。
    单步近似，大 ``t_cam`` 或深度噪声下可多次调用迭代。

    :return: 成功且运动返回码为 0 时 ``(0, {..., "move_code": 0})``；任一步失败时返回非 0 与 ``error`` 等字段。
    """
    pr = arm.default_is_radian if pose_is_radian is None else pose_is_radian
    code, pose = get_tcp_pose(arm, is_radian=pr)
    if code != 0:
        return code, {"error": "get_tcp_pose failed", "arm_code": code}

    pbc, pbdata = pixel_to_base(
        u,
        v,
        depth,
        rgb_intrinsics,
        pose,
        t_cam_origin_in_tcp_mm,
        tcp_pose_is_radian=bool(pr),
        depth_unit=depth_unit,
        R_cam_in_tcp=R_cam_in_tcp,
    )
    if pbc != 0:
        return pbc, pbdata

    P_base = pbdata["P_base_mm"]
    ac, adata = tcp_pose_align_camera_z_to_target_in_base_mm(
        pose,
        P_base,
        t_cam_origin_in_tcp_mm,
        tcp_pose_is_radian=bool(pr),
        R_cam_in_tcp=R_cam_in_tcp,
        world_up=world_up,
    )
    if ac != 0:
        return ac, adata

    tp = adata["tcp_pose"]
    rcx = set_tcp_pose(
        arm,
        x=tp[0],
        y=tp[1],
        z=tp[2],
        roll=tp[3],
        pitch=tp[4],
        yaw=tp[5],
        is_radian=pr,
        speed=speed,
        wait=wait,
        **kwargs,
    )
    out: Dict[str, Any] = {
        **adata,
        "pixel_to_base": pbdata,
        "move_code": rcx,
    }
    return (0 if rcx == 0 else rcx), out


def align_tcp_to_pixel_translate_only(
    arm: XArmAPI,
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    pose_is_radian: Optional[bool] = None,
    depth_unit: str = "mm",
    R_cam_in_tcp: Optional[Any] = None,
    speed: Optional[float] = None,
    wait: bool = True,
    dry_run: bool = False,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    **TCP 姿态不变**，仅平移 (x,y,z)，使 (u,v) 对应物点落在光轴上（投影到图像主点）。

    与 ``align_tcp_to_pixel``（**位置不变、改姿态** 指向目标）不同。
    """
    pr = arm.default_is_radian if pose_is_radian is None else pose_is_radian
    code, pose = get_tcp_pose(arm, is_radian=pr)
    if code != 0:
        return code, {"error": "get_tcp_pose failed", "arm_code": code}

    pbc, pbdata = pixel_to_base(
        u,
        v,
        depth,
        rgb_intrinsics,
        pose,
        t_cam_origin_in_tcp_mm,
        tcp_pose_is_radian=bool(pr),
        depth_unit=depth_unit,
        R_cam_in_tcp=R_cam_in_tcp,
    )
    if pbc != 0:
        return pbc, pbdata

    R_ct = None if R_cam_in_tcp is None else np.asarray(R_cam_in_tcp, dtype=np.float64).reshape(3, 3)
    ac, adata = tcp_pose_translate_to_center_pixel_in_base_mm(
        pose,
        pbdata["P_cam_mm"],
        pbdata["P_base_mm"],
        t_cam_origin_in_tcp_mm,
        tcp_pose_is_radian=bool(pr),
        R_cam_in_tcp=R_ct,
    )
    if ac != 0:
        return ac, adata

    tp = adata["tcp_pose"]
    out: Dict[str, Any] = {
        **adata,
        "pixel_to_base": pbdata,
    }
    if dry_run:
        out["move_code"] = None
        out["dry_run"] = True
        return 0, out

    rcx = set_tcp_pose(
        arm,
        x=tp[0],
        y=tp[1],
        z=tp[2],
        roll=tp[3],
        pitch=tp[4],
        yaw=tp[5],
        is_radian=pr,
        speed=speed,
        wait=wait,
        **kwargs,
    )
    out["move_code"] = rcx
    out["dry_run"] = False
    return (0 if rcx == 0 else rcx), out


def _depth_and_rgb_for_align_from_realsense(
    u: int,
    v: int,
    *,
    serial: Optional[str] = None,
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
) -> Tuple[int, Dict[str, Any]]:
    """
    若进程内已 ``set_plan_depth_camera``，从该 **单条** RealSense 管道取彩对齐深与内参；否则
    使用 ``camera.get_aligned_depth_and_intrinsics`` 单帧开流（独立 pipeline，适合无 server 的 CLI）。
    """
    from .plan_depth_camera import get_plan_depth_camera
    from .plan_camera_depth import sample_depth_m_and_rgb_intrinsics_from_plan_camera

    cam = get_plan_depth_camera()
    if cam is not None:
        return sample_depth_m_and_rgb_intrinsics_from_plan_camera(cam, int(u), int(v))

    from .camera import get_aligned_depth_and_intrinsics

    return get_aligned_depth_and_intrinsics(
        int(u),
        int(v),
        serial=serial,
        width=width,
        height=height,
        fps=fps,
    )


def align_tcp_to_pixel_from_realsense(
    arm: XArmAPI,
    u: int,
    v: int,
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    serial: Optional[str] = None,
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
    pose_is_radian: Optional[bool] = None,
    R_cam_in_tcp: Optional[Any] = None,
    world_up: Optional[Any] = None,
    speed: Optional[float] = None,
    wait: bool = True,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    采 **单帧** 对齐深度与内参，再调用 ``align_tcp_to_pixel``（**旋转对准**：位置不变）。

    已 ``set_plan_depth_camera`` 时复用同一条流（不另开 pipeline）；否则用 ``pyrealsense2`` 单帧开流。
    平移对准请用 ``align_tcp_to_pixel_translate_only_from_realsense``。
    """
    dc, cap = _depth_and_rgb_for_align_from_realsense(
        int(u),
        int(v),
        serial=serial,
        width=width,
        height=height,
        fps=fps,
    )
    if dc != 0:
        return dc, cap

    depth_m = float(cap["depth_m"])
    rgb = cap["rgb"]
    return align_tcp_to_pixel(
        arm,
        float(u),
        float(v),
        depth_m,
        rgb,
        t_cam_origin_in_tcp_mm,
        pose_is_radian=pose_is_radian,
        depth_unit="m",
        R_cam_in_tcp=R_cam_in_tcp,
        world_up=world_up,
        speed=speed,
        wait=wait,
        **kwargs,
    )


def align_tcp_to_pixel_translate_only_from_realsense(
    arm: XArmAPI,
    u: int,
    v: int,
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    serial: Optional[str] = None,
    width: Optional[int] = None,
    height: Optional[int] = None,
    fps: Optional[int] = None,
    pose_is_radian: Optional[bool] = None,
    R_cam_in_tcp: Optional[Any] = None,
    speed: Optional[float] = None,
    wait: bool = True,
    dry_run: bool = False,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    采单帧对齐深度与内参后，调用 ``align_tcp_to_pixel_translate_only``（**仅平移**、姿态不变）。

    已 ``set_plan_depth_camera`` 时复用同一条流；否则单帧开流。参见 ``_depth_and_rgb_for_align_from_realsense``。
    """
    dc, cap = _depth_and_rgb_for_align_from_realsense(
        int(u),
        int(v),
        serial=serial,
        width=width,
        height=height,
        fps=fps,
    )
    if dc != 0:
        return dc, cap

    depth_m = float(cap["depth_m"])
    rgb = cap["rgb"]
    return align_tcp_to_pixel_translate_only(
        arm,
        float(u),
        float(v),
        depth_m,
        rgb,
        t_cam_origin_in_tcp_mm,
        pose_is_radian=pose_is_radian,
        depth_unit="m",
        R_cam_in_tcp=R_cam_in_tcp,
        speed=speed,
        wait=wait,
        dry_run=dry_run,
        **kwargs,
    )
