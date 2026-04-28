"""验证 ``run_tcp_pose_plan(..., pipeline=...)`` 对 ``move_along_optical_axis`` 注入 pipeline。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

_REPO = Path(__file__).resolve().parents[2]
if str(_REPO) not in sys.path:
    sys.path.insert(0, str(_REPO))

from callfunc import tcp_pose_runner as tpr  # noqa: E402


class TestTcpPoseRunnerPipeline(unittest.TestCase):
    def test_move_along_gets_pipeline_kwarg(self) -> None:
        arm = MagicMock()
        pipe = object()
        plan = {
            "steps": [{"action": "move_along_optical_axis", "params": {"distance_mm": 50.0}}],
            "stop_on_error": False,
        }
        mock_move = MagicMock(return_value=(0, {}))
        with patch.dict(tpr.ACTION_HANDLERS, {"move_along_optical_axis": mock_move}, clear=False):
            with patch.object(tpr, "return_to_initial_tcp_pose", return_value=0):
                tpr.run_tcp_pose_plan(arm, plan, skip_pre_initial_return=True, pipeline=pipe)

        mock_move.assert_called_once()
        _, kwargs = mock_move.call_args
        self.assertIs(kwargs.get("pipeline"), pipe)
        self.assertEqual(kwargs.get("distance_mm"), 50.0)


if __name__ == "__main__":
    unittest.main()
