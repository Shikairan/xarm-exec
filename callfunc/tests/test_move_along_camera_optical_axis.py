#!/usr/bin/env python3
"""
真机测试：保持姿态不变，使末端（及相机）沿 **相机光轴**（拍摄中心方向，相机系 +Z）平移一段距离。

默认平移 **30 mm（3 cm）**，方向为「沿视线指向场景」；加 ``--backward`` 则沿光轴反向。

实现见 ``callfunc.xarm_func.move_tcp_along_camera_optical_axis`` 与 ``callfunc.vision_geometry.camera_optical_axis_unit_in_base``。

使用前确认无障碍、行程安全；务必先 ``--dry-run`` 核对目标位姿。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_REPO_TESTS = Path(__file__).resolve().parent
_REPO_ROOT = _REPO_TESTS.parent
_SDK = _REPO_ROOT.parent / "xArm-Python-SDK"
for _p in (_REPO_ROOT.parent, _SDK):
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from callfunc.xarm_func import XArmAPI, get_tcp_pose, move_tcp_along_camera_optical_axis


def main() -> None:
    parser = argparse.ArgumentParser(
        description="沿相机光轴平移末端（默认 30mm ≈ 3cm）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )
    parser.add_argument("--ip", required=True, help="机械臂 IP")
    parser.add_argument(
        "--distance-mm",
        type=float,
        default=30.0,
        help="沿光轴平移距离（毫米），默认 30 即 3 厘米",
    )
    parser.add_argument(
        "--backward",
        action="store_true",
        help="沿光轴反向平移（相机「后退」离开场景方向，取决于安装）",
    )
    parser.add_argument("--speed", type=float, default=50.0, help="set_position speed")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只打印当前/目标 TCP，不运动",
    )
    parser.add_argument(
        "--tcp-radian",
        action="store_true",
        help="与 get_tcp_pose(..., is_radian=True) 一致",
    )

    args = parser.parse_args()
    is_radian = bool(args.tcp_radian)

    arm = XArmAPI(args.ip)
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)

    rc, out = move_tcp_along_camera_optical_axis(
        arm,
        float(args.distance_mm),
        backward=args.backward,
        speed=args.speed,
        wait=True,
        dry_run=args.dry_run,
        pose_is_radian=is_radian,
    )
    if out.get("error"):
        print(out, file=sys.stderr)
        arm.disconnect()
        sys.exit(1)

    print("camera +Z in base (unit):", out["direction_unit_base"])
    print("delta_xyz_mm:", out["delta_mm"])
    print("before_tcp [mm, rpy]:", out["before_pose"])
    print("target_tcp [mm, rpy]:", out["target_pose"])

    if not args.dry_run:
        print("set_tcp_pose code:", out.get("move_code"))
        code2, pose2 = get_tcp_pose(arm, is_radian=is_radian)
        print("after_tcp:", pose2 if code2 == 0 else f"code={code2}")

    arm.disconnect()
    raise SystemExit(0 if rc == 0 else 1)


if __name__ == "__main__":
    main()
