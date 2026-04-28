"""
纯 Mock 单测：不连 RealSense / 真臂。
"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, call, patch

import numpy as np

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

import callfunc.continuous_optical_depth_stop as cod  # noqa: E402


_MOD = "callfunc.continuous_optical_depth_stop"


class _FakeDepthFrame:
    def __init__(self, arr: np.ndarray) -> None:
        self._arr = arr

    def get_data(self) -> np.ndarray:
        return self._arr


class _FakeAligned:
    def __init__(self, df: _FakeDepthFrame | None) -> None:
        self._df = df

    def get_depth_frame(self):
        return self._df


class _FakeFrames:
    pass


class TestContinuousOpticalDepthStop(unittest.TestCase):
    def _make_pipeline(self, depth_arr: np.ndarray):
        pipeline = MagicMock()
        profile = MagicMock()
        dev = MagicMock()
        ds = MagicMock()
        ds.get_depth_scale.return_value = 0.001
        dev.first_depth_sensor.return_value = ds
        profile.get_device.return_value = dev
        cp = MagicMock()
        ci = MagicMock()
        ci.ppx = 640.0
        ci.ppy = 360.0
        cp.get_intrinsics.return_value = ci
        profile.get_stream.return_value.as_video_stream_profile.return_value = cp
        pipeline.get_active_profile.return_value = profile

        align_obj = MagicMock()

        def proc(_frames):
            return _FakeAligned(_FakeDepthFrame(depth_arr))

        align_obj.process.side_effect = proc
        return pipeline, align_obj

    @patch(f"{_MOD}.move_tcp_along_camera_optical_axis")
    @patch(f"{_MOD}.rs")
    def test_stops_on_depth_threshold_calls_emergency_stop(
        self, mock_rs: MagicMock, mock_move: MagicMock
    ) -> None:
        mock_move.return_value = (0, {"mock_move": True})
        mock_rs.stream.color = object()

        depth = np.zeros((720, 1280), dtype=np.uint16)
        depth[360, 640] = 40

        pipeline, align_obj = self._make_pipeline(depth)

        class _AlignFac:
            def __call__(self, *_a, **_k):
                return align_obj

        mock_rs.align.side_effect = _AlignFac()

        frames_iter = iter([_FakeFrames(), _FakeFrames()])
        pipeline.wait_for_frames.side_effect = lambda **_k: next(frames_iter)

        arm = MagicMock()
        arm.get_is_moving.return_value = True
        arm.clean_error.return_value = 0
        arm.clean_warn.return_value = 0
        arm.motion_enable.return_value = 0
        arm.set_state.return_value = 0

        with patch(f"{_MOD}.time.sleep"):
            code, info = cod.continuous_optical_depth_stop(
                arm,
                pipeline,
                distance_mm=120.0,
                speed=50.0,
                max_travel_mm=300.0,
                motion_settle_s=10.0,
                verbose=False,
            )

        self.assertEqual(code, 0)
        self.assertEqual(info.get("stop_reason"), "depth_threshold")
        self.assertAlmostEqual(info.get("final_depth_mm", 0), 40.0, delta=1.0)
        self.assertEqual(info.get("threshold_mm"), 120.0)
        self.assertEqual(info.get("distance_mm_input"), 120.0)
        arm.emergency_stop.assert_called()
        rec = info.get("recovery")
        self.assertIsInstance(rec, dict)
        self.assertIn("clean_error", rec)
        self.assertEqual(rec.get("clean_error"), 0)
        arm.assert_has_calls(
            [
                call.emergency_stop(),
                call.clean_error(),
                call.clean_warn(),
                call.motion_enable(True),
                call.set_state(0),
            ],
            any_order=False,
        )

    @patch(f"{_MOD}.move_tcp_along_camera_optical_axis")
    @patch(f"{_MOD}.rs")
    def test_distance_mm_below_100_clamps_threshold_stops_at_70mm(
        self, mock_rs: MagicMock, mock_move: MagicMock
    ) -> None:
        """入参 50mm 时有效阈值为 100mm；深度 70mm 仍应急停（70<=100），且返回字典反映钳位。"""
        mock_move.return_value = (0, {"mock_move": True})
        mock_rs.stream.color = object()

        depth = np.zeros((720, 1280), dtype=np.uint16)
        depth[360, 640] = 70

        pipeline, align_obj = self._make_pipeline(depth)

        class _AlignFac:
            def __call__(self, *_a, **_k):
                return align_obj

        mock_rs.align.side_effect = _AlignFac()

        frames_iter = iter([_FakeFrames(), _FakeFrames()])
        pipeline.wait_for_frames.side_effect = lambda **_k: next(frames_iter)

        arm = MagicMock()
        arm.get_is_moving.return_value = True
        arm.clean_error.return_value = 0
        arm.clean_warn.return_value = 0
        arm.motion_enable.return_value = 0
        arm.set_state.return_value = 0

        with patch(f"{_MOD}.time.sleep"):
            code, info = cod.continuous_optical_depth_stop(
                arm,
                pipeline,
                distance_mm=50.0,
                motion_settle_s=10.0,
                verbose=False,
            )

        self.assertEqual(code, 0)
        self.assertEqual(info.get("threshold_mm"), 100.0)
        self.assertEqual(info.get("distance_mm_input"), 50.0)
        self.assertAlmostEqual(info.get("final_depth_mm", 0), 70.0, delta=1.0)
        self.assertIn("recovery", info)
        arm.assert_has_calls(
            [
                call.emergency_stop(),
                call.clean_error(),
                call.clean_warn(),
                call.motion_enable(True),
                call.set_state(0),
            ],
            any_order=False,
        )

    @patch(f"{_MOD}.move_tcp_along_camera_optical_axis")
    @patch(f"{_MOD}.rs")
    def test_motion_finished_without_threshold(self, mock_rs: MagicMock, mock_move: MagicMock) -> None:
        mock_move.return_value = (0, {"mock_move": True})
        mock_rs.stream.color = object()

        depth = np.zeros((720, 1280), dtype=np.uint16)
        depth[360, 640] = 500

        pipeline, align_obj = self._make_pipeline(depth)

        class _AlignFac:
            def __call__(self, *_a, **_k):
                return align_obj

        mock_rs.align.side_effect = _AlignFac()

        pipeline.wait_for_frames.return_value = _FakeFrames()

        arm = MagicMock()
        arm.get_is_moving.side_effect = [True, False]

        t = [0.0]

        def mono():
            t[0] += 0.3
            return t[0]

        with patch.object(cod.time, "monotonic", side_effect=mono):
            code, info = cod.continuous_optical_depth_stop(
                arm,
                pipeline,
                distance_mm=60.0,
                motion_settle_s=0.2,
                max_poll_seconds=300.0,
                verbose=False,
            )

        self.assertEqual(code, 1)
        self.assertEqual(info.get("stop_reason"), "motion_finished")
        arm.clean_error.assert_not_called()

    @patch(f"{_MOD}.move_tcp_along_camera_optical_axis")
    @patch(f"{_MOD}.rs")
    def test_depth_threshold_recovery_can_be_disabled(
        self, mock_rs: MagicMock, mock_move: MagicMock
    ) -> None:
        mock_move.return_value = (0, {"mock_move": True})
        mock_rs.stream.color = object()
        depth = np.zeros((720, 1280), dtype=np.uint16)
        depth[360, 640] = 40
        pipeline, align_obj = self._make_pipeline(depth)

        class _AlignFac:
            def __call__(self, *_a, **_k):
                return align_obj

        mock_rs.align.side_effect = _AlignFac()
        frames_iter = iter([_FakeFrames(), _FakeFrames()])
        pipeline.wait_for_frames.side_effect = lambda **_k: next(frames_iter)

        arm = MagicMock()
        arm.get_is_moving.return_value = True

        with patch(f"{_MOD}.time.sleep"):
            code, info = cod.continuous_optical_depth_stop(
                arm,
                pipeline,
                distance_mm=120.0,
                motion_settle_s=10.0,
                verbose=False,
                enable_post_depth_recovery=False,
            )

        self.assertEqual(code, 0)
        self.assertNotIn("recovery", info)
        arm.emergency_stop.assert_called_once()
        arm.clean_error.assert_not_called()


if __name__ == "__main__":
    unittest.main()
