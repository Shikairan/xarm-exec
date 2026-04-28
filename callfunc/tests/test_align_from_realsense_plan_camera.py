"""
``align_tcp_to_pixel_*_from_realsense``：已注册 ``plan_depth_camera`` 时走 ``plan_camera_depth``，
未注册时走 ``camera.get_aligned_depth_and_intrinsics``。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

_SDK = _REPO_ROOT / "xArm-Python-SDK"
if _SDK.is_dir() and str(_SDK) not in sys.path:
    sys.path.insert(0, str(_SDK))

from callfunc import xarm_func  # noqa: E402

_RGB = {
    "width": 1280,
    "height": 720,
    "fx": 900.0,
    "fy": 900.0,
    "ppx": 640.0,
    "ppy": 360.0,
    "model": "brown",
    "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
}


class TestAlignFromRealsensePlanCameraBranch(unittest.TestCase):
    def setUp(self) -> None:
        self._arm = MagicMock()
        self._arm.default_is_radian = False
        self._arm.get_position.return_value = (0, [100.0, 0.0, 200.0, 180.0, 0.0, 0.0])
        self._arm.set_position.return_value = 0

    @patch("callfunc.camera.get_aligned_depth_and_intrinsics")
    @patch("callfunc.plan_depth_camera.get_plan_depth_camera")
    @patch("callfunc.plan_camera_depth.sample_depth_m_and_rgb_intrinsics_from_plan_camera")
    def test_translate_only_uses_sample_when_plan_cam_registered(
        self, m_sample: MagicMock, m_gpc: MagicMock, m_gadi: MagicMock
    ) -> None:
        m_gpc.return_value = object()
        m_sample.return_value = (
            0,
            {"depth_m": 0.5, "rgb": dict(_RGB), "color_width": 1280, "color_height": 720},
        )
        m_gadi.return_value = (-99, {"error": "should not be called"})

        with patch.object(
            xarm_func,
            "align_tcp_to_pixel_translate_only",
            return_value=(0, {"ok": True}),
        ) as m_atpt:
            code, out = xarm_func.align_tcp_to_pixel_translate_only_from_realsense(
                self._arm, 100, 200, (0.0, 0.0, 50.0)
            )
        self.assertEqual(code, 0)
        m_sample.assert_called_once()
        m_gadi.assert_not_called()
        m_atpt.assert_called_once()
        cargs = m_atpt.call_args[0]
        self.assertAlmostEqual(cargs[3], 0.5)  # depth_m

    @patch("callfunc.camera.get_aligned_depth_and_intrinsics")
    @patch("callfunc.plan_depth_camera.get_plan_depth_camera")
    @patch("callfunc.plan_camera_depth.sample_depth_m_and_rgb_intrinsics_from_plan_camera")
    def test_translate_only_uses_get_aligned_when_no_plan_cam(
        self, m_sample: MagicMock, m_gpc: MagicMock, m_gadi: MagicMock
    ) -> None:
        m_gpc.return_value = None
        m_gadi.return_value = (
            0,
            {"depth_m": 0.4, "rgb": dict(_RGB), "color_width": 1280, "color_height": 720},
        )

        with patch.object(
            xarm_func,
            "align_tcp_to_pixel_translate_only",
            return_value=(0, {"ok": True}),
        ):
            xarm_func.align_tcp_to_pixel_translate_only_from_realsense(
                self._arm, 100, 200, (0.0, 0.0, 50.0)
            )
        m_sample.assert_not_called()
        m_gadi.assert_called_once()

    @patch("callfunc.camera.get_aligned_depth_and_intrinsics")
    @patch("callfunc.plan_depth_camera.get_plan_depth_camera")
    @patch("callfunc.plan_camera_depth.sample_depth_m_and_rgb_intrinsics_from_plan_camera")
    def test_rotate_from_realsense_uses_sample_when_plan_cam_registered(
        self, m_sample: MagicMock, m_gpc: MagicMock, m_gadi: MagicMock
    ) -> None:
        m_gpc.return_value = object()
        m_sample.return_value = (
            0,
            {"depth_m": 0.55, "rgb": dict(_RGB), "color_width": 1280, "color_height": 720},
        )

        with patch.object(
            xarm_func,
            "align_tcp_to_pixel",
            return_value=(0, {"ok": True}),
        ) as m_atp:
            code, _ = xarm_func.align_tcp_to_pixel_from_realsense(
                self._arm, 320, 240, (0.0, 0.0, 50.0)
            )
        self.assertEqual(code, 0)
        m_sample.assert_called_once()
        m_gadi.assert_not_called()
        m_atp.assert_called_once()

    def test_sample_from_plan_camera_ok(self) -> None:
        from callfunc.plan_camera_depth import (  # noqa: E402
            sample_depth_m_and_rgb_intrinsics_from_plan_camera,
        )

        scale = 0.001
        raw = int(0.5 / scale)
        d = np.zeros((720, 1280), dtype=np.uint16)
        for dy in range(-1, 2):
            for dx in range(-1, 2):
                d[360 + dy, 640 + dx] = raw

        cam = MagicMock()
        cam.get_color_intrinsics.return_value = dict(_RGB)
        cam.get_depth_frame.return_value = d
        cam.get_depth_scale.return_value = scale

        dc, cap = sample_depth_m_and_rgb_intrinsics_from_plan_camera(cam, 640, 360)
        self.assertEqual(dc, 0)
        self.assertIn("depth_m", cap)
        self.assertIn("rgb", cap)
        self.assertAlmostEqual(cap["depth_m"], 0.5, places=2)

    def test_sample_pixel_oob(self) -> None:
        from callfunc.plan_camera_depth import (  # noqa: E402
            sample_depth_m_and_rgb_intrinsics_from_plan_camera,
        )

        cam = MagicMock()
        cam.get_color_intrinsics.return_value = dict(_RGB)
        dc, cap = sample_depth_m_and_rgb_intrinsics_from_plan_camera(cam, 2000, 10)
        self.assertEqual(dc, -4)
        self.assertIn("error", cap)


if __name__ == "__main__":
    unittest.main()
