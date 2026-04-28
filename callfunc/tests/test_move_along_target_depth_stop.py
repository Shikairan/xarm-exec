"""
验证 ``move_tcp_along_camera_optical_axis_to_target_depth``（经 ``Movement.move_along_optical_axis`` + ``set_plan_depth_camera``）
在深度读数进入容差后结束循环，且不再追加无效步。

使用 Mock 相机（按调用次数返回递减深度）与 Mock 机械臂（``get_position``/``set_position`` 成功），无需 RealSense / 真机。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

_SDK = _REPO_ROOT.parent / "xArm-Python-SDK"
if _SDK.is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from callfunc.Movement import move_along_optical_axis  # noqa: E402
from callfunc.plan_depth_camera import clear_plan_depth_camera, set_plan_depth_camera  # noqa: E402


class _FakeDepthCam:
    """每次 ``get_depth_frame`` / ``get_depth_blocking`` 返回中心像素深度按序列变化（毫米）。"""

    def __init__(self, depths_mm: list[float]) -> None:
        self._seq = list(depths_mm)
        self._idx = 0
        self._scale = 0.001

    def get_depth_scale(self) -> float:
        return self._scale

    def get_color_intrinsics(self) -> dict:
        return {"width": 1280, "height": 720}

    def _next_array(self) -> np.ndarray:
        if self._idx >= len(self._seq):
            mm = self._seq[-1]
        else:
            mm = self._seq[self._idx]
        self._idx += 1
        raw = max(1, int(round(mm / (self._scale * 1000.0))))
        h, w = 720, 1280
        arr = np.zeros((h, w), dtype=np.uint16)
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                vv, uu = 360 + dy, 640 + dx
                if 0 <= vv < h and 0 <= uu < w:
                    arr[vv, uu] = raw
        return arr

    def get_depth_frame(self) -> np.ndarray | None:
        return self._next_array()

    def get_depth_blocking(self) -> np.ndarray | None:
        return self.get_depth_frame()


class TestMoveAlongTargetDepthStop(unittest.TestCase):
    def tearDown(self) -> None:
        clear_plan_depth_camera()

    def test_stops_when_depth_within_tolerance(self) -> None:
        # 100 -> 40 -> 25：最后一次读数等于目标 25mm（在 tolerance_mm=2 内），应不再追加步进
        cam = _FakeDepthCam([100.0, 40.0, 25.0])
        set_plan_depth_camera(cam)

        arm = MagicMock()
        arm.default_is_radian = False
        arm.get_position.return_value = (0, [0.0, 0.0, 400.0, 180.0, 0.0, 0.0])
        arm.set_position.return_value = 0

        code, data = move_along_optical_axis(
            arm,
            25.0,
            dry_run=False,
            step_mm=30.0,
            tolerance_mm=2.0,
            max_iterations=20,
        )

        self.assertEqual(code, 0, data)
        self.assertEqual(data.get("control"), "target_depth")
        self.assertAlmostEqual(data["final_depth_mm"], 25.0, places=2)
        self.assertEqual(data["target_depth_mm"], 25.0)
        iters = data.get("iterations") or []
        # 前两轮读数超差会各走一步，第三轮读数已达标则不再移动
        self.assertLessEqual(len(iters), 2, iters)

        n_set = arm.set_position.call_count
        self.assertLessEqual(n_set, 2, "达标后不应再继续沿光轴步进")

    def test_dry_run_no_arm_motion(self) -> None:
        cam = _FakeDepthCam([300.0])
        set_plan_depth_camera(cam)
        arm = MagicMock()
        arm.default_is_radian = False

        code, data = move_along_optical_axis(arm, 25.0, dry_run=True)
        self.assertEqual(code, 0)
        self.assertTrue(data.get("dry_run"))
        self.assertIn("current_depth_mm", data)
        arm.set_position.assert_not_called()


if __name__ == "__main__":
    unittest.main()
