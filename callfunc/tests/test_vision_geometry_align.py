#!/usr/bin/env python3
"""单元测试：R↔rpy 往返与相机对准几何。"""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[1]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from vision_geometry import (  # noqa: E402
    R_base_tcp_to_rpy,
    camera_optical_axis_unit_in_base,
    rpy_to_R_base_tcp,
    tcp_pose_align_camera_z_to_target_in_base_mm,
    tcp_pose_translate_to_center_pixel_in_base_mm,
)


class TestRpyInverse(unittest.TestCase):
    def test_roundtrip_random(self) -> None:
        rng = np.random.default_rng(42)
        for _ in range(100):
            r, p, y = (float(rng.uniform(-1.2, 1.2)) for _ in range(3))
            R = rpy_to_R_base_tcp(r, p, y)
            r2, p2, y2 = R_base_tcp_to_rpy(R)
            R2 = rpy_to_R_base_tcp(r2, p2, y2)
            self.assertLess(np.linalg.norm(R - R2), 1e-9)


class TestCameraOpticalAxis(unittest.TestCase):
    def test_unit_norm(self) -> None:
        u = camera_optical_axis_unit_in_base(
            [100.0, 200.0, 300.0, 10.0, -20.0, 30.0],
            tcp_pose_is_radian=False,
        )
        self.assertAlmostEqual(float(np.linalg.norm(u)), 1.0, places=9)


class TestTranslateCenterPixel(unittest.TestCase):
    def test_parallel_ray(self) -> None:
        pose = [100.0, 200.0, 300.0, 0.0, 0.0, 0.0]
        code, out = tcp_pose_translate_to_center_pixel_in_base_mm(
            pose,
            [10.0, 0.0, 100.0],
            [110.0, 200.0, 400.0],
            [0.0, 0.0, 0.0],
            tcp_pose_is_radian=False,
        )
        self.assertEqual(code, 0)
        zh = camera_optical_axis_unit_in_base(pose, tcp_pose_is_radian=False)
        Pv = np.array([110.0, 200.0, 400.0])
        On = np.array(out["O_cam_new_mm"])
        w = Pv - On
        self.assertLess(float(np.linalg.norm(np.cross(w, zh))), 1e-8)


class TestAlignCameraZ(unittest.TestCase):
    def test_optical_axis_points_to_target(self) -> None:
        pose = [100.0, 200.0, 300.0, 0.0, 15.0, -30.0]
        t_cam = [0.0, 0.0, 40.0]
        code, out = tcp_pose_align_camera_z_to_target_in_base_mm(
            pose,
            [500.0, 100.0, 50.0],
            t_cam,
            tcp_pose_is_radian=False,
        )
        self.assertEqual(code, 0)
        tp = out["tcp_pose"]
        r, p, y = [math.radians(tp[3]), math.radians(tp[4]), math.radians(tp[5])]
        R_bt = rpy_to_R_base_tcp(r, p, y)
        z_cam_in_base = R_bt @ np.array([0.0, 0.0, 1.0])
        O = np.array(out["camera_origin_base_mm"])
        P = np.array([500.0, 100.0, 50.0])
        d = P - O
        d = d / np.linalg.norm(d)
        self.assertGreater(float(np.dot(z_cam_in_base, d)), 1.0 - 1e-6)


if __name__ == "__main__":
    unittest.main()
