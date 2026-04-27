#!/usr/bin/env python3
"""
验证「对准像素」几何链路：无 ``--ip`` 时使用合成 TCP 与深度，只打印 JSON。

提供 ``--ip`` 时连接机械臂读取当前 TCP 并打印目标位姿；``--execute`` 才会调用 ``align_tcp_to_pixel`` 运动（否则仅几何预览）。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[1]
_PARENT = _REPO.parent
_SDK = _PARENT / "xArm-Python-SDK"
for _p in (_PARENT, _SDK):
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from callfunc.vision_geometry import (  # noqa: E402
    pixel_to_base,
    tcp_pose_align_camera_z_to_target_in_base_mm,
)


def _mock_intrinsics(w: int = 640, h: int = 480) -> dict:
    fx = fy = float(w) * 0.8
    cx = (float(w) - 1.0) * 0.5
    cy = (float(h) - 1.0) * 0.5
    return {
        "fx": fx,
        "fy": fy,
        "ppx": cx,
        "ppy": cy,
        "width": w,
        "height": h,
        "model": "mock",
        "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
    }


def main() -> None:
    p = argparse.ArgumentParser(description="对准像素：几何预览 / 可选真机执行")
    p.add_argument("--ip", type=str, default=None, help="机械臂 IP；省略则使用合成 TCP")
    p.add_argument("--u", type=float, default=320.0)
    p.add_argument("--v", type=float, default=240.0)
    p.add_argument("--depth-m", type=float, default=0.5, help="深度（米）")
    p.add_argument("--tx", type=float, default=0.0)
    p.add_argument("--ty", type=float, default=0.0)
    p.add_argument("--tz", type=float, default=50.0)
    p.add_argument(
        "--execute",
        action="store_true",
        help="在提供 --ip 时真实调用 align_tcp_to_pixel（否则只打印几何结果）",
    )
    args = p.parse_args()

    t_cam = [args.tx, args.ty, args.tz]
    intr = _mock_intrinsics()

    if args.ip:
        from callfunc.xarm_func import XArmAPI, align_tcp_to_pixel, get_tcp_pose

        arm = XArmAPI(args.ip)
        arm.motion_enable(enable=True)
        arm.set_mode(0)
        arm.set_state(0)
        code, tcp_pose = get_tcp_pose(arm, is_radian=False)
        if code != 0:
            print("get_tcp_pose failed", code, file=sys.stderr)
            arm.disconnect()
            sys.exit(1)
        pr = False
    else:
        tcp_pose = [300.0, 0.0, 350.0, 180.0, 0.0, 0.0]
        pr = False
        arm = None

    pb = pixel_to_base(
        args.u,
        args.v,
        args.depth_m,
        intr,
        tcp_pose,
        t_cam,
        tcp_pose_is_radian=pr,
        depth_unit="m",
    )
    if pb[0] != 0:
        print(json.dumps(pb[1], ensure_ascii=False))
        if arm is not None:
            arm.disconnect()
        sys.exit(1)

    P_base = pb[1]["P_base_mm"]
    ac, adata = tcp_pose_align_camera_z_to_target_in_base_mm(
        tcp_pose,
        P_base,
        t_cam,
        tcp_pose_is_radian=pr,
    )
    out = {"pixel_to_base": pb[1], "align": adata, "code_align": ac}
    print(json.dumps(out, indent=2, ensure_ascii=False))

    if args.ip and args.execute:
        rc, res = align_tcp_to_pixel(
            arm,
            args.u,
            args.v,
            args.depth_m,
            intr,
            t_cam,
            pose_is_radian=False,
            depth_unit="m",
            speed=50.0,
            wait=True,
        )
        print("align_tcp_to_pixel return:", rc, "move_code:", res.get("move_code"))

    if arm is not None:
        arm.disconnect()


if __name__ == "__main__":
    main()
