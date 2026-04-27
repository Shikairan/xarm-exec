#!/usr/bin/env python3
"""
连接机械臂，读取当前 TCP，写入 ``callfunc/initial_tcp_pose.json``。

供 ``Movement.return_to_initial_tcp_pose`` 在每次计划前回位使用。请在仓库根目录执行::

    python test-tool/save_initial_tcp_pose.py --arm-ip 192.168.1.198
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from xarm.wrapper import XArmAPI  # noqa: E402

from callfunc.xarm_func import get_tcp_pose  # noqa: E402

DEFAULT_OUT = _ROOT / "callfunc" / "initial_tcp_pose.json"


def main() -> int:
    p = argparse.ArgumentParser(description="将当前 TCP 写入 callfunc/initial_tcp_pose.json")
    p.add_argument("--arm-ip", required=True, help="机械臂控制器 IP")
    p.add_argument(
        "--out",
        type=Path,
        default=DEFAULT_OUT,
        help=f"输出 JSON 路径，默认 {DEFAULT_OUT}",
    )
    p.add_argument(
        "--is-radian",
        action="store_true",
        help="读位姿时 roll/pitch/yaw 使用弧度（默认与机械臂一致：度）",
    )
    p.add_argument("--speed", type=float, default=100.0, help="写入 JSON 的默认运动速度")
    p.add_argument("--wait", action="store_true", default=True, help="写入 JSON 的 wait（默认 True）")
    p.add_argument("--no-wait", action="store_true", help="JSON 中 wait 设为 false")
    args = p.parse_args()

    arm = XArmAPI(args.arm_ip)
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)

    # 与机械臂 default 一致读位姿；仅当指定 --is-radian 时强制弧度
    is_rad = True if args.is_radian else bool(arm.default_is_radian)
    code, pose = get_tcp_pose(arm, is_radian=is_rad)
    arm.disconnect()

    if code != 0 or not pose or len(pose) < 6:
        print(f"get_tcp_pose 失败: code={code} pose={pose!r}", file=sys.stderr)
        return 1

    wait = not args.no_wait
    data = {
        "x": float(pose[0]),
        "y": float(pose[1]),
        "z": float(pose[2]),
        "roll": float(pose[3]),
        "pitch": float(pose[4]),
        "yaw": float(pose[5]),
        "is_radian": bool(is_rad),
        "speed": float(args.speed),
        "wait": bool(wait),
    }

    out_path = args.out.resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
        f.write("\n")

    print(f"已写入 {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
