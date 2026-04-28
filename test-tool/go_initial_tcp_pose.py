#!/usr/bin/env python3
"""
连接 xArm 并运动到仓库内 [`callfunc/initial_tcp_pose.json`](../callfunc/initial_tcp_pose.json) 规定的 TCP 位姿。

在仓库根目录执行::

    python test-tool/go_initial_tcp_pose.py --arm-ip 192.168.1.198

等价于调用 ``Movement.return_to_initial_tcp_pose``（文件缺失或无效时退回 ``xarm_func.RETURN_TO_INITIAL_TCP_POSE_PARAMS``）。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from xarm.wrapper import XArmAPI  # noqa: E402

from callfunc.Movement import return_to_initial_tcp_pose  # noqa: E402


def main() -> int:
    p = argparse.ArgumentParser(description="运动到 initial_tcp_pose.json 中的位姿")
    p.add_argument("--arm-ip", required=True, help="xArm 控制器 IP")
    args = p.parse_args()

    arm = XArmAPI(args.arm_ip)
    try:
        arm.motion_enable(True)
        arm.set_mode(0)
        arm.set_state(0)
        code = int(return_to_initial_tcp_pose(arm))
        print("code:", code)
        return 0 if code == 0 else 1
    finally:
        try:
            arm.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
