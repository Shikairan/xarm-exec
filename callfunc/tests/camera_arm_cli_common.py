"""
test_arm_cli / test_camera_arm_cli 共用的参数解析与执行逻辑。

- ``use_realsense=True``：对齐子命令走 ``camera_arm`` 内 RealSense 单帧接口。
- ``use_realsense=False``：不打开相机；对齐使用占位 RGB 内参 + 默认深度（米），调用
  ``align_tcp_to_pixel*`` 无相机版本。参数列表与相机版一致。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Optional, Tuple

_REPO_TESTS = Path(__file__).resolve().parent
_REPO_ROOT = _REPO_TESTS.parent
_SDK = _REPO_ROOT.parent / "xArm-Python-SDK"
for _p in (_REPO_ROOT.parent, _SDK):
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from callfunc.camera_arm import (
    DEFAULT_T_CAM_ORIGIN_IN_TCP_MM,
    align_camera_to_pixel,
    align_view_by_translation,
    move_along_optical_axis,
)
from callfunc.xarm_func import (
    XArmAPI,
    align_tcp_to_pixel,
    align_tcp_to_pixel_translate_only,
)


def offline_rgb_intrinsics(width: int, height: int) -> dict:
    """无相机硬件时的占位内参（与 exec_xarm.offline_rgb_intrinsics 一致）。"""
    cx = (float(width) - 1.0) * 0.5
    cy = (float(height) - 1.0) * 0.5
    fx = fy = float(width) * 0.8
    return {
        "fx": fx,
        "fy": fy,
        "ppx": cx,
        "ppy": cy,
        "width": width,
        "height": height,
        "model": "offline_placeholder",
        "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
    }


# 无 RealSense 时 align 使用的默认深度（米）与占位分辨率（与 offline 内参一致）
DEFAULT_OFFLINE_DEPTH_M = 0.5
DEFAULT_OFFLINE_W = 640
DEFAULT_OFFLINE_H = 480


def _t_cam_kwargs(tx: Optional[float], ty: Optional[float], tz: Optional[float]) -> dict:
    if tx is None and ty is None and tz is None:
        return {}
    t0, t1, t2 = DEFAULT_T_CAM_ORIGIN_IN_TCP_MM
    return {
        "t_cam_mm": (
            t0 if tx is None else tx,
            t1 if ty is None else ty,
            t2 if tz is None else tz,
        )
    }


def _t_cam_sequence(args: Any) -> Tuple[float, float, float]:
    tkw = _t_cam_kwargs(getattr(args, "tx", None), getattr(args, "ty", None), getattr(args, "tz", None))
    if "t_cam_mm" in tkw:
        return tuple(tkw["t_cam_mm"])  # type: ignore[return-value]
    return DEFAULT_T_CAM_ORIGIN_IN_TCP_MM


def _connect(ip: str) -> XArmAPI:
    arm = XArmAPI(ip)
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)
    return arm


def _realsense_kwargs(args: Any) -> dict:
    d: dict = {}
    if getattr(args, "serial", None) is not None:
        d["serial"] = args.serial
    if getattr(args, "width", None) is not None:
        d["width"] = args.width
    if getattr(args, "height", None) is not None:
        d["height"] = args.height
    if getattr(args, "fps", None) is not None:
        d["fps"] = args.fps
    return d


def build_parser(*, description: str, epilog: str) -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=description,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=epilog,
    )
    parser.add_argument("--ip", required=True, help="机械臂 IP")
    parser.add_argument("--speed", type=float, default=50.0, help="笛卡尔 speed")
    parser.add_argument(
        "--tcp-radian",
        action="store_true",
        help="TCP 角度为弧度（与 arm 默认一致时可省略）",
    )

    sub = parser.add_subparsers(dest="cmd", required=True)

    p_opt = sub.add_parser(
        "optical",
        help="沿光轴闭环至目标测距 distance_mm（须本进程已 set_plan_depth_camera）",
    )
    p_opt.add_argument(
        "--distance-mm",
        type=float,
        default=30.0,
        help="目标测距（毫米），默认 30",
    )
    p_opt.add_argument(
        "--backward",
        action="store_true",
        help="目标闭环中多由深度误差定方向，该标志常被忽略；开环位移见 xarm_func.move_tcp_along_camera_optical_axis",
    )
    p_opt.add_argument(
        "--dry-run",
        action="store_true",
        help="只读深度与目标差，不运动",
    )

    p_aln = sub.add_parser(
        "align",
        help="平移对准：姿态不变（translate-only 对准像素）",
    )
    p_aln.add_argument("--x", type=float, default=320.0, help="像素列，默认 320")
    p_aln.add_argument("--y", type=float, default=240.0, help="像素行，默认 240")
    p_aln.add_argument("--dry-run", action="store_true", help="只计算目标位姿，不运动")
    p_aln.add_argument("--tx", type=float, default=None, help="覆盖手眼 tx(mm)")
    p_aln.add_argument("--ty", type=float, default=None)
    p_aln.add_argument("--tz", type=float, default=None)
    _add_realsense_optional(p_aln)

    p_rot = sub.add_parser(
        "align_rotate",
        help="旋转对准：位置不变（旋转使光轴指向像素）",
    )
    p_rot.add_argument("--x", type=float, default=320.0)
    p_rot.add_argument("--y", type=float, default=240.0)
    p_rot.add_argument("--tx", type=float, default=None)
    p_rot.add_argument("--ty", type=float, default=None)
    p_rot.add_argument("--tz", type=float, default=None)
    _add_realsense_optional(p_rot)

    p_all = sub.add_parser("all", help="先 align（平移）再 align_rotate（旋转）")
    p_all.add_argument("--x", type=float, default=320.0)
    p_all.add_argument("--y", type=float, default=240.0)
    p_all.add_argument("--tx", type=float, default=None)
    p_all.add_argument("--ty", type=float, default=None)
    p_all.add_argument("--tz", type=float, default=None)
    _add_realsense_optional(p_all)

    return parser


def _add_realsense_optional(p: argparse.ArgumentParser) -> None:
    p.add_argument("--serial", type=str, default=None, help="RealSense 序列号（仅连接相机时有效）")
    p.add_argument("--width", type=int, default=None, help="锁定流分辨率宽（仅连接相机时有效）")
    p.add_argument("--height", type=int, default=None, help="锁定流分辨率高（仅连接相机时有效）")
    p.add_argument("--fps", type=int, default=None, help="帧率（仅连接相机时有效）")


def run_cli(*, use_realsense: bool) -> int:
    desc = (
        "机械臂 + 相机像素对准（RealSense 单帧）"
        if use_realsense
        else "机械臂像素对准（不连接摄像头：占位内参与默认深度）"
    )
    _optical_note = (
        "子命令 optical 的 distance_mm 为「目标测距」，须本进程已 set_plan_depth_camera"
        "（如与 server 同进程、RealSenseRgbUdpDepth 已 start）。未注册将失败；开环固定位移请用"
        " xarm_func.move_tcp_along_camera_optical_axis。"
    )
    epilog = (
        "连接 RealSense 时 align 系列从相机读取深度与内参。" + _optical_note
        if use_realsense
        else (
            "不连接摄像头：align 系列使用占位内参 "
            f"{DEFAULT_OFFLINE_W}x{DEFAULT_OFFLINE_H} 与默认深度 {DEFAULT_OFFLINE_DEPTH_M} m；"
            "与相机版参数相同，结果仅作几何链路验证，非真实测量。" + _optical_note
        )
    )
    parser = build_parser(description=desc, epilog=epilog)
    args = parser.parse_args()
    pr = bool(args.tcp_radian)
    pose_kw = {"pose_is_radian": pr if args.tcp_radian else None}

    arm = _connect(args.ip)
    exit_code = 0

    try:
        if args.cmd == "optical":
            code, info = move_along_optical_axis(
                arm,
                args.distance_mm,
                backward=args.backward,
                dry_run=args.dry_run,
                speed=args.speed,
                **pose_kw,
            )
            print("code:", code)
            print(json.dumps(info, indent=2, ensure_ascii=False))
            if code != 0:
                exit_code = 1

        elif args.cmd == "align":
            exit_code = _run_align(arm, args, use_realsense=use_realsense, pose_kw=pose_kw)

        elif args.cmd == "align_rotate":
            exit_code = _run_align_rotate(arm, args, use_realsense=use_realsense, pose_kw=pose_kw)

        else:
            exit_code = _run_all(arm, args, use_realsense=use_realsense, pose_kw=pose_kw)

    finally:
        arm.disconnect()

    return exit_code


def _warn_ignored_realsense_flags(args: Any) -> None:
    if any(
        getattr(args, k, None) is not None
        for k in ("serial", "width", "height", "fps")
    ):
        print(
            "提示: 当前为无相机模式，已忽略 --serial / --width / --height / --fps。",
            file=sys.stderr,
        )


def _run_align(arm: XArmAPI, args: Any, *, use_realsense: bool, pose_kw: dict) -> int:
    tkw = _t_cam_kwargs(args.tx, args.ty, args.tz)
    rsk = _realsense_kwargs(args)
    if use_realsense:
        code, info = align_view_by_translation(
            arm,
            args.x,
            args.y,
            speed=args.speed,
            dry_run=args.dry_run,
            **pose_kw,
            **tkw,
            **rsk,
        )
    else:
        _warn_ignored_realsense_flags(args)
        t_cam = _t_cam_sequence(args)
        rgb = offline_rgb_intrinsics(DEFAULT_OFFLINE_W, DEFAULT_OFFLINE_H)
        code, info = align_tcp_to_pixel_translate_only(
            arm,
            float(args.x),
            float(args.y),
            DEFAULT_OFFLINE_DEPTH_M,
            rgb,
            t_cam,
            speed=args.speed,
            dry_run=args.dry_run,
            depth_unit="m",
            **pose_kw,
        )
    print("code:", code)
    print(json.dumps(info, indent=2, ensure_ascii=False))
    return 1 if code != 0 else 0


def _run_align_rotate(arm: XArmAPI, args: Any, *, use_realsense: bool, pose_kw: dict) -> int:
    tkw = _t_cam_kwargs(args.tx, args.ty, args.tz)
    rsk = _realsense_kwargs(args)
    if use_realsense:
        code, info = align_camera_to_pixel(
            arm,
            args.x,
            args.y,
            speed=args.speed,
            **pose_kw,
            **tkw,
            **rsk,
        )
    else:
        _warn_ignored_realsense_flags(args)
        t_cam = _t_cam_sequence(args)
        rgb = offline_rgb_intrinsics(DEFAULT_OFFLINE_W, DEFAULT_OFFLINE_H)
        code, info = align_tcp_to_pixel(
            arm,
            float(args.x),
            float(args.y),
            DEFAULT_OFFLINE_DEPTH_M,
            rgb,
            t_cam,
            speed=args.speed,
            depth_unit="m",
            **pose_kw,
        )
    print("code:", code)
    print(json.dumps(info, indent=2, ensure_ascii=False))
    return 1 if code != 0 else 0


def _run_all(arm: XArmAPI, args: Any, *, use_realsense: bool, pose_kw: dict) -> int:
    tkw = _t_cam_kwargs(args.tx, args.ty, args.tz)
    rsk = _realsense_kwargs(args)
    if use_realsense:
        code1, info1 = align_view_by_translation(
            arm,
            args.x,
            args.y,
            speed=args.speed,
            dry_run=False,
            **pose_kw,
            **tkw,
            **rsk,
        )
        print("=== align (translate) ===")
        print("code:", code1)
        print(json.dumps(info1, indent=2, ensure_ascii=False))
        if code1 != 0:
            return 1
        code2, info2 = align_camera_to_pixel(
            arm,
            args.x,
            args.y,
            speed=args.speed,
            **pose_kw,
            **tkw,
            **rsk,
        )
        print("=== align_rotate ===")
        print("code:", code2)
        print(json.dumps(info2, indent=2, ensure_ascii=False))
        return 1 if code2 != 0 else 0

    _warn_ignored_realsense_flags(args)
    t_cam = _t_cam_sequence(args)
    rgb = offline_rgb_intrinsics(DEFAULT_OFFLINE_W, DEFAULT_OFFLINE_H)
    code1, info1 = align_tcp_to_pixel_translate_only(
        arm,
        float(args.x),
        float(args.y),
        DEFAULT_OFFLINE_DEPTH_M,
        rgb,
        t_cam,
        speed=args.speed,
        dry_run=False,
        depth_unit="m",
        **pose_kw,
    )
    print("=== align (translate) ===")
    print("code:", code1)
    print(json.dumps(info1, indent=2, ensure_ascii=False))
    if code1 != 0:
        return 1
    code2, info2 = align_tcp_to_pixel(
        arm,
        float(args.x),
        float(args.y),
        DEFAULT_OFFLINE_DEPTH_M,
        rgb,
        t_cam,
        speed=args.speed,
        depth_unit="m",
        **pose_kw,
    )
    print("=== align_rotate ===")
    print("code:", code2)
    print(json.dumps(info2, indent=2, ensure_ascii=False))
    return 1 if code2 != 0 else 0


def main_entry(*, use_realsense: bool) -> None:
    raise SystemExit(run_cli(use_realsense=use_realsense))
