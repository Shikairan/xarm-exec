#!/usr/bin/env python3
"""
真机小测试：读取当前 TCP（基座笛卡尔），再在附近加一小段随机偏移后运动到位。

使用前确认工作空间无障碍、速度与偏移在安全范围内；建议先用 --dry-run。
"""

from __future__ import annotations

import argparse
import random
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[2]
_SDK = _ROOT / "xArm-Python-SDK"
for _p in (_ROOT, _SDK):
    if _p.is_dir() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from callfunc.xarm_func import XArmAPI, get_tcp_pose, set_tcp_pose


def main() -> None:
    parser = argparse.ArgumentParser(description="读取 TCP 后末端随机小偏移（笛卡尔）")
    parser.add_argument("--ip", required=True, help="机械臂 IP")
    parser.add_argument(
        "--max-delta-mm",
        type=float,
        default=5.0,
        help="x/y/z 各轴随机偏移的最大绝对值（毫米）",
    )
    parser.add_argument(
        "--max-delta-deg",
        type=float,
        default=2.0,
        help="roll/pitch/yaw 随机偏移的最大绝对值（度）",
    )
    parser.add_argument("--speed", type=float, default=50.0, help="TCP 运动 speed 参数（与 SDK 一致）")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只打印当前位姿与目标位姿，不发起运动",
    )
    parser.add_argument("--seed", type=int, default=None, help="随机种子，便于复现")

    args = parser.parse_args()
    if args.seed is not None:
        random.seed(args.seed)

    arm = XArmAPI(args.ip)
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)

    code, pose = get_tcp_pose(arm, is_radian=False)
    if code != 0:
        print("get_tcp_pose 失败, code=", code, file=sys.stderr)
        arm.disconnect()
        sys.exit(1)

    x, y, z, roll, pitch, yaw = pose
    dx = random.uniform(-args.max_delta_mm, args.max_delta_mm)
    dy = random.uniform(-args.max_delta_mm, args.max_delta_mm)
    dz = random.uniform(-args.max_delta_mm, args.max_delta_mm)
    dr = random.uniform(-args.max_delta_deg, args.max_delta_deg)
    dp = random.uniform(-args.max_delta_deg, args.max_delta_deg)
    dyaw = random.uniform(-args.max_delta_deg, args.max_delta_deg)

    nx, ny, nz = x + dx, y + dy, z + dz
    nroll, npitch, nyaw = roll + dr, pitch + dp, yaw + dyaw

    print("before_tcp [mm, deg]:", [round(v, 3) for v in pose])
    print(
        "delta_xyz_mm:",
        round(dx, 4),
        round(dy, 4),
        round(dz, 4),
        "delta_rpy_deg:",
        round(dr, 4),
        round(dp, 4),
        round(dyaw, 4),
    )
    print(
        "target_tcp [mm, deg]:",
        [round(nx, 3), round(ny, 3), round(nz, 3), round(nroll, 3), round(npitch, 3), round(nyaw, 3)],
    )

    if args.dry_run:
        arm.disconnect()
        raise SystemExit(0)

    rc = set_tcp_pose(
        arm,
        x=nx,
        y=ny,
        z=nz,
        roll=nroll,
        pitch=npitch,
        yaw=nyaw,
        is_radian=False,
        speed=args.speed,
        wait=True,
    )
    print("set_tcp_pose code:", rc)

    code2, pose2 = get_tcp_pose(arm, is_radian=False)
    print("after_tcp [mm, deg]:", pose2 if code2 == 0 else f"code={code2}")

    arm.disconnect()


if __name__ == "__main__":
    main()
