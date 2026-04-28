"""
连续光轴逼近 + 深度阈值停车：单次长位移（``wait=False``）并行轮询对齐深度，采样深度 ≤ 阈值时 ``emergency_stop()``，
随后（默认）短延时并 ``clean_error`` / ``clean_warn`` / ``motion_enable(True)`` / ``set_state(0)`` 以便后续计划步骤可继续运动。

由 ``Movement.move_along_optical_axis(..., pipeline=...)`` 惰性导入；须由调用方提供已 ``start()`` 的 ``rs.pipeline``。
阈值下限：有效停车阈值 ``threshold_mm = distance_mm if distance_mm > 100 else 100``（毫米）。
"""

from __future__ import annotations

import sys
import time
from typing import Any, Dict, Optional, Tuple

import numpy as np
import pyrealsense2 as rs
from xarm.wrapper import XArmAPI

from callfunc.xarm_func import move_tcp_along_camera_optical_axis


def _median_depth_mm_at_pixel(
    depth: np.ndarray,
    ui: int,
    vi: int,
    scale: float,
    *,
    half: int = 1,
) -> Tuple[int, float, str]:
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


def _resolve_uv_from_pipeline(rs_mod: Any, pipeline: Any, depth_shape: Tuple[int, int]) -> Tuple[int, int]:
    """彩色主点像素；失败则用深度图中心。"""
    dh, dw = depth_shape
    try:
        profile = pipeline.get_active_profile()
        cp = profile.get_stream(rs_mod.stream.color).as_video_stream_profile()
        ci = cp.get_intrinsics()
        ui = int(round(ci.ppx))
        vi = int(round(ci.ppy))
        if 0 <= ui < dw and 0 <= vi < dh:
            return ui, vi
    except Exception:
        pass
    return dw // 2, dh // 2


_MIN_THRESHOLD_MM = 100.0


def _recover_arm_ready_after_depth_stop(arm: XArmAPI, *, settle_s: float) -> Dict[str, Any]:
    """
    深度达标后 ``emergency_stop`` 调用后的就绪恢复：短延时 + ``clean_error`` / ``clean_warn`` +
    ``motion_enable(True)`` / ``set_state(0)``（与 xArm SDK 文档一致：清错后须重新使能并就绪）。
    """
    time.sleep(float(settle_s))
    out: Dict[str, Any] = {
        "settle_s": float(settle_s),
        "clean_error": int(arm.clean_error()),
        "clean_warn": int(arm.clean_warn()),
        "motion_enable": int(arm.motion_enable(True)),
        "set_state": int(arm.set_state(0)),
    }
    return out


def continuous_optical_depth_stop(
    arm: XArmAPI,
    pipeline: Any,
    *,
    distance_mm: float = 60.0,
    speed: float = 50.0,
    max_travel_mm: float = 400.0,
    backward: bool = False,
    dry_run: bool = False,
    u: Optional[int] = None,
    v: Optional[int] = None,
    pose_is_radian: Optional[bool] = None,
    R_cam_in_tcp: Optional[Any] = None,
    poll_timeout_ms: int = 500,
    loop_sleep_s: float = 0.0,
    max_poll_seconds: float = 120.0,
    motion_settle_s: float = 0.25,
    verbose: bool = True,
    recover_settle_s: float = 0.1,
    enable_post_depth_recovery: bool = True,
    **kwargs: Any,
) -> Tuple[int, Dict[str, Any]]:
    """
    :param distance_mm: 期望停车阈值（毫米）；有效阈值不低于 100mm（见 ``threshold_mm``）。
    :param max_travel_mm: 单次沿光轴指令位移上限（连续一段直线）。
    :param motion_settle_s: 启动运动后至少经过该时间才信任 ``get_is_moving()==False`` 为「自然走完」。
    :param verbose: 为 True 时每帧有效深度向 stderr 打印一行（便于现场观察）。
    :param recover_settle_s: 深度达标急停后、执行清错/使能前就绪前的短暂等待（秒）。
    :param enable_post_depth_recovery: 为 True 时，仅在 ``stop_reason: depth_threshold`` 成功路径上在返回前做就绪恢复。
    """
    distance_mm_input = float(distance_mm)
    threshold_mm = distance_mm_input if distance_mm_input > _MIN_THRESHOLD_MM else _MIN_THRESHOLD_MM

    rcx, move_out = move_tcp_along_camera_optical_axis(
        arm,
        float(max_travel_mm),
        backward=backward,
        R_cam_in_tcp=R_cam_in_tcp,
        pose_is_radian=pose_is_radian,
        speed=speed,
        wait=False,
        dry_run=dry_run,
        **kwargs,
    )
    if rcx != 0:
        return rcx, {
            "error": "move_tcp_along_camera_optical_axis failed",
            "move": move_out,
            "distance_mm_input": distance_mm_input,
            "threshold_mm": threshold_mm,
        }

    profile = pipeline.get_active_profile()
    depth_sensor = profile.get_device().first_depth_sensor()
    scale = float(depth_sensor.get_depth_scale())
    align = rs.align(rs.stream.color)

    t0 = time.monotonic()
    last_depth_mm: Optional[float] = None
    samples = 0
    last_ui: Optional[int] = None
    last_vi: Optional[int] = None

    while True:
        elapsed = time.monotonic() - t0
        if elapsed > max_poll_seconds:
            if arm.get_is_moving():
                arm.emergency_stop()
            return -3, {
                "stop_reason": "timeout",
                "threshold_mm": threshold_mm,
                "distance_mm_input": distance_mm_input,
                "final_depth_mm": last_depth_mm,
                "elapsed_s": elapsed,
                "move": move_out,
            }

        if elapsed >= motion_settle_s and not arm.get_is_moving():
            pix = None if last_ui is None or last_vi is None else [last_ui, last_vi]
            return 1, {
                "stop_reason": "motion_finished",
                "threshold_mm": threshold_mm,
                "distance_mm_input": distance_mm_input,
                "final_depth_mm": last_depth_mm,
                "warning": "位移自然结束时尚未达到深度阈值",
                "pixel": pix,
                "samples": samples,
                "elapsed_s": time.monotonic() - t0,
                "move": move_out,
            }

        try:
            frames = pipeline.wait_for_frames(timeout_ms=int(poll_timeout_ms))
        except RuntimeError:
            continue

        aligned = align.process(frames)
        df = aligned.get_depth_frame()
        if not df:
            continue

        arr = np.asanyarray(df.get_data())
        h, w = int(arr.shape[0]), int(arr.shape[1])
        if u is not None and v is not None:
            ui, vi = int(u), int(v)
        else:
            ui, vi = _resolve_uv_from_pipeline(rs, pipeline, (h, w))
        last_ui, last_vi = ui, vi

        dc, depth_mm, err = _median_depth_mm_at_pixel(arr, ui, vi, scale)
        samples += 1
        if dc == 0:
            last_depth_mm = depth_mm
            if verbose:
                print(
                    "[continuous_optical_depth_stop] "
                    f"current_depth_mm={depth_mm:.2f} threshold_mm={threshold_mm:.2f} "
                    f"pixel=({ui},{vi}) sample={samples} elapsed_s={time.monotonic() - t0:.2f}",
                    file=sys.stderr,
                    flush=True,
                )
            if depth_mm <= threshold_mm:
                arm.emergency_stop()
                recovery: Optional[Dict[str, Any]] = None
                if enable_post_depth_recovery:
                    recovery = _recover_arm_ready_after_depth_stop(
                        arm, settle_s=recover_settle_s
                    )
                payload: Dict[str, Any] = {
                    "stop_reason": "depth_threshold",
                    "threshold_mm": threshold_mm,
                    "distance_mm_input": distance_mm_input,
                    "final_depth_mm": depth_mm,
                    "pixel": [ui, vi],
                    "samples": samples,
                    "elapsed_s": time.monotonic() - t0,
                    "move": move_out,
                }
                if recovery is not None:
                    payload["recovery"] = recovery
                return 0, payload

        if loop_sleep_s > 0:
            time.sleep(float(loop_sleep_s))
