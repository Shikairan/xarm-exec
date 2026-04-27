#!/usr/bin/env python3
"""
验证 ``move_along_optical_axis`` 在「与 server 相同」的 ``set_plan_depth_camera`` 接线下的行为。

1) **默认**：``RealSenseRgbUdpDepth`` + ``dry_run=True`` — 只读深度、不连真臂。
2) **``--mock-loop``**：无相机；用 Mock 深度序列 + Mock 臂，验证**到达目标距离后停止**（见 ``callfunc.tests.test_move_along_target_depth_stop``）。

仓库根目录::

    python test-tool/smoke_move_along_depth.py
    python test-tool/smoke_move_along_depth.py --udp-url udp://127.0.0.1:19999/
    python test-tool/smoke_move_along_depth.py --mock-loop
"""

from __future__ import annotations

import argparse
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))
if str(_ROOT / "rsserver") not in sys.path:
    sys.path.insert(0, str(_ROOT / "rsserver"))


def _run_mock_loop_tests() -> int:
    suite = unittest.defaultTestLoader.loadTestsFromName(
        "callfunc.tests.test_move_along_target_depth_stop.TestMoveAlongTargetDepthStop"
    )
    r = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if r.wasSuccessful() else 1


def _run_realsense_dry_run(udp_url: str) -> int:
    from realsense_rgb_udp_depth import RealSenseRgbUdpDepth  # noqa: E402

    from callfunc.Movement import move_along_optical_axis  # noqa: E402
    from callfunc.plan_depth_camera import clear_plan_depth_camera, set_plan_depth_camera  # noqa: E402

    cam = RealSenseRgbUdpDepth(udp_url)
    try:
        cam.start()
        set_plan_depth_camera(cam)
        arm = MagicMock(name="arm_stub")
        code, data = move_along_optical_axis(
            arm,
            999.0,
            dry_run=True,
        )
        print("move_along_optical_axis (dry_run, target_depth mode) return code:", code)
        print("data:", data)
        if code != 0:
            print("FAIL: 未读到有效深度或相机错误", file=sys.stderr)
            return 1
        if not data.get("dry_run") or "current_depth_mm" not in data:
            print("FAIL: 返回结构异常", file=sys.stderr)
            return 1
        print("OK: 已获得 current_depth_mm =", data.get("current_depth_mm"))
        return 0
    finally:
        clear_plan_depth_camera()
        cam.stop()


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument(
        "--mock-loop",
        action="store_true",
        help="不启 RealSense；运行单元测试验证「达标即停」闭环逻辑",
    )
    p.add_argument(
        "--udp-url",
        default="udp://10.213.35.42:18080/",
        help="与 server 一致（仅非 --mock-loop 时使用）",
    )
    args = p.parse_args()

    if args.mock_loop:
        return _run_mock_loop_tests()
    return _run_realsense_dry_run(args.udp_url)


if __name__ == "__main__":
    raise SystemExit(main())
