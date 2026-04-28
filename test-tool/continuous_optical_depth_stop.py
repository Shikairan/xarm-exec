#!/usr/bin/env python3
"""
命令行入口：连续光轴逼近 + 深度阈值停车。

实现位于 [`callfunc/continuous_optical_depth_stop.py`](../callfunc/continuous_optical_depth_stop.py)；本脚本仅负责路径/bootstrap 与 CLI。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any, Tuple

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

_SDK = _ROOT / "xArm-Python-SDK"
if (_SDK / "xarm").is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

import pyrealsense2 as rs  # noqa: E402
from xarm.wrapper import XArmAPI  # noqa: E402

from callfunc.continuous_optical_depth_stop import continuous_optical_depth_stop  # noqa: E402


def _start_default_pipeline(rs_mod: Any) -> Tuple[Any, Any]:
    """demo CLI：启动与 rsserver 默认相近的 1280x720 彩色+深度。"""
    cfg = rs_mod.config()
    cfg.enable_stream(rs_mod.stream.color, 1280, 720, rs_mod.format.bgr8, 30)
    cfg.enable_stream(rs_mod.stream.depth, 1280, 720, rs_mod.format.z16, 30)
    pipeline = rs_mod.pipeline()
    profile = pipeline.start(cfg)
    return pipeline, profile


def main() -> int:
    p = argparse.ArgumentParser(description="连续光轴 + 深度阈值停车（实验）")
    p.add_argument("--arm-ip", required=True, help="xArm 控制器 IP")
    p.add_argument("--distance-mm", type=float, default=60.0, help="深度 ≤ 有效阈值 (mm) 时急停（有效阈值不低于 100mm）")
    p.add_argument("--speed", type=float, default=50.0, help="笛卡尔 speed")
    p.add_argument("--max-travel-mm", type=float, default=400.0, help="单次沿光轴最大位移")
    p.add_argument("--backward", action="store_true", help="沿光轴反向（远离）")
    p.add_argument("--max-poll-seconds", type=float, default=120.0)
    p.add_argument(
        "--quiet",
        action="store_true",
        help="关闭深度逐帧打印（默认开启 verbose）",
    )
    args = p.parse_args()

    try:
        import pyrealsense2 as rs_cli
    except ImportError as e:
        print("CLI 需要 pyrealsense2（请 pip install pyrealsense2）:", e, file=sys.stderr)
        return 2

    arm = XArmAPI(args.arm_ip)
    arm.motion_enable(enable=True)
    arm.set_mode(0)
    arm.set_state(0)

    pipeline, _prof = _start_default_pipeline(rs_cli)
    try:
        code, info = continuous_optical_depth_stop(
            arm,
            pipeline,
            distance_mm=args.distance_mm,
            speed=args.speed,
            max_travel_mm=args.max_travel_mm,
            backward=args.backward,
            max_poll_seconds=args.max_poll_seconds,
            verbose=not args.quiet,
        )
        print("code:", code)
        print("info:", info)
        return 0 if code == 0 else 1
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass
        try:
            arm.disconnect()
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
