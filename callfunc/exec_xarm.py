#!/usr/bin/env python3
"""
眼在手上：单点像素 + 深度 (+ 内参 + TCP 位姿 + 手眼平移近似) → 基座坐标验证脚本。

运行目录：建议在仓库根目录执行::
    python -m callfunc.exec_xarm --ip <机械臂IP> --camera ...
或::
    python callfunc/exec_xarm.py --ip ...

依赖：已安装 xarm、numpy；相机分支需 pyrealsense2。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

# 允许 ``python callfunc/exec_xarm.py`` 从仓库根目录启动
_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir():
    sys.path.insert(0, str(_SDK))

from callfunc.camera import (
    get_aligned_depth_and_intrinsics,
    get_realsense_intrinsics,
)
from callfunc.vision_geometry import pixel_to_base
from callfunc.xarm_func import XArmAPI, get_tcp_pose


def offline_rgb_intrinsics(width: int, height: int) -> dict:
    """无相机硬件时的占位内参（仅用于链路自测，勿用于标定）。"""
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


def _parse_tcp_mock(s: str) -> list[float]:
    parts = [float(x.strip()) for x in s.split(",")]
    if len(parts) != 6:
        raise ValueError("mock tcp pose need 6 numbers: x,y,z,roll,pitch,yaw")
    return parts


def main() -> None:
    parser = argparse.ArgumentParser(
        description="眼在手简化验证：像素+深度 → P_cam / P_base（mm）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
说明:
  - 默认使用 xArm RPY 顺序: R = Rz(yaw)*Ry(pitch)*Rx(roll)（固定轴，见 vision_geometry）。
  - 深度须与 RGB 对齐：--camera 单次开流读取对齐深度与内参；默认由设备选择分辨率（无需填宽高）。
  - t_cam_* 为相机光心在 TCP 坐标系下的位置(mm)；验证阶段常粗略估计，误差较大。
  - --offline 无 RealSense 时使用占位内参，仅验证数学链路。
        """,
    )
    parser.add_argument("--ip", type=str, default=None, help="机械臂 IP（无 --mock-arm 时必填）")
    parser.add_argument(
        "--mock-arm",
        action="store_true",
        help="不连接机械臂，使用 --mock-tcp-pose 代替 get_tcp_pose",
    )
    parser.add_argument(
        "--mock-tcp-pose",
        type=str,
        default="300,0,350,180,0,0",
        help="mock 位姿 x,y,z(mm),roll,pitch,yaw；单位由 --tcp-radian 决定（默认度）",
    )
    parser.add_argument(
        "--tcp-radian",
        action="store_true",
        help="上述 TCP 角度解释为弧度（与 get_tcp_pose(..., is_radian=True) 一致）",
    )
    parser.add_argument(
        "--u",
        type=float,
        default=320.0,
        help="像素列 u（0 起始，须 < 图像宽度；1280 宽时最大为 1279）",
    )
    parser.add_argument(
        "--v",
        type=float,
        default=240.0,
        help="像素行 v（0 起始，须 < 图像高度；720 高时最大为 719）",
    )

    parser.add_argument(
        "--camera",
        action="store_true",
        help="从 RealSense 采单帧对齐深度（须安装 pyrealsense2）",
    )
    parser.add_argument(
        "--offline",
        action="store_true",
        help="无 RealSense：占位内参 + 可配合 --depth-m；勿与 --camera 同用",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=None,
        help="锁定相机分辨率宽；省略则使用设备默认（与 RealSense 当前默认档一致）",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=None,
        help="锁定分辨率 high；须与 --width 同时指定或同时省略",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=None,
        help="帧率；省略则设备默认（锁定分辨率时未指定则 30）",
    )
    parser.add_argument("--serial", type=str, default=None, help="RealSense 序列号")
    parser.add_argument(
        "--depth-m",
        type=float,
        default=None,
        help="手动指定深度(米)，不采相机；与 --camera 二选一",
    )

    parser.add_argument(
        "--tx",
        type=float,
        default=0.0,
        help="相机光心在 TCP 系的 x(mm)，验证用手眼平移近似",
    )
    parser.add_argument("--ty", type=float, default=0.0, help="同上 y(mm)")
    parser.add_argument("--tz", type=float, default=0.0, help="同上 z(mm)")

    parser.add_argument(
        "--json",
        action="store_true",
        help="输出 JSON",
    )

    args = parser.parse_args()

    if (args.width is None) != (args.height is None):
        print("错误: --width 与 --height 须同时省略（设备默认）或同时指定", file=sys.stderr)
        raise SystemExit(2)

    if args.camera and args.offline:
        print("错误: --camera 与 --offline 互斥", file=sys.stderr)
        raise SystemExit(2)

    t_cam = [args.tx, args.ty, args.tz]
    tcp_pose_is_radian = args.tcp_radian

    arm = None
    # ---- TCP pose ----
    if args.mock_arm:
        tcp_pose = _parse_tcp_mock(args.mock_tcp_pose)
        tcp_code = 0
    else:
        if not args.ip:
            print("错误: 请提供 --ip 或使用 --mock-arm", file=sys.stderr)
            raise SystemExit(2)
        arm = XArmAPI(args.ip)
        arm.motion_enable(enable=True)
        arm.set_mode(0)
        arm.set_state(0)
        tcp_code, tcp_pose = get_tcp_pose(arm, is_radian=tcp_pose_is_radian)
        if tcp_code != 0:
            print("get_tcp_pose 失败:", tcp_code, file=sys.stderr)
            arm.disconnect()
            raise SystemExit(1)

    # ---- Depth ----
    if args.camera and args.depth_m is not None:
        print("错误: --camera 与 --depth-m 不要同时使用", file=sys.stderr)
        if arm is not None:
            arm.disconnect()
        raise SystemExit(2)

    depth_val: float
    depth_unit: str

    if args.depth_m is not None:
        depth_val = float(args.depth_m)
        depth_unit = "m"
    elif args.camera:
        dc, cap = get_aligned_depth_and_intrinsics(
            int(args.u),
            int(args.v),
            serial=args.serial,
            width=args.width,
            height=args.height,
            fps=args.fps,
        )
        if dc != 0:
            print("读取深度/内参失败:", cap, file=sys.stderr)
            if arm is not None:
                arm.disconnect()
            raise SystemExit(1)
        depth_val = cap["depth_m"]
        depth_unit = "m"
        rgb_intr = cap["rgb"]
    else:
        depth_val = 1.0
        depth_unit = "m"
        print("提示: 未指定 --camera 或 --depth-m，使用占位深度 1.0 m", file=sys.stderr)

    # ---- Intrinsics ----
    cam_meta: dict = {}
    if args.camera:
        cam_meta = {
            "color_width": cap.get("color_width"),
            "color_height": cap.get("color_height"),
            "fps": cap.get("fps"),
        }
    elif args.offline:
        ow = args.width if args.width is not None else 640
        oh = args.height if args.height is not None else 480
        rgb_intr = offline_rgb_intrinsics(ow, oh)
        cam_meta = {"placeholder_width": ow, "placeholder_height": oh}
    else:
        icode, intr = get_realsense_intrinsics(
            width=args.width,
            height=args.height,
            fps=args.fps,
            serial=args.serial,
        )
        if icode != 0:
            print("读取内参失败:", intr, file=sys.stderr)
            if arm is not None:
                arm.disconnect()
            raise SystemExit(1)
        rgb_intr = intr["rgb"]
        cam_meta = {
            "color_width": intr.get("color_width"),
            "color_height": intr.get("color_height"),
            "fps": intr.get("fps"),
        }

    pcode, result = pixel_to_base(
        args.u,
        args.v,
        depth_val,
        rgb_intr,
        tcp_pose,
        t_cam,
        tcp_pose_is_radian=tcp_pose_is_radian,
        depth_unit=depth_unit,
        R_cam_in_tcp=None,
    )

    out = {
        "tcp_pose": tcp_pose,
        "tcp_pose_is_radian": tcp_pose_is_radian,
        "u": args.u,
        "v": args.v,
        "depth_raw": depth_val,
        "depth_unit": depth_unit,
        "t_cam_origin_in_tcp_mm": t_cam,
        "pixel_to_base_code": pcode,
        "result": result,
        "offline_intrinsics": args.offline,
        "camera_stream": cam_meta,
    }

    if arm is not None:
        arm.disconnect()

    ang_note = "(rad)" if tcp_pose_is_radian else "(deg)"
    if args.json:
        print(json.dumps(out, indent=2, ensure_ascii=False))
    else:
        print("TCP pose:", tcp_pose, ang_note)
        print("depth:", depth_val, depth_unit)
        if cam_meta:
            print("camera stream:", cam_meta)
        print("pixel_to_base:", pcode, result)

    raise SystemExit(0 if pcode == 0 else 1)


if __name__ == "__main__":
    main()
