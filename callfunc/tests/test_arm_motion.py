"""ArmMotion 与 Movement 模块级函数对 xarm_func 的委托（Mock，无需真机）。"""

from __future__ import annotations

import sys
import types
from pathlib import Path
from unittest.mock import MagicMock, patch

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

pytest.importorskip("numpy")

from callfunc.Movement import (  # noqa: E402
    ArmMotion,
    align_pixel_depth_rotate,
    align_pixel_depth_translate,
    move_to_pose,
)


def test_arm_motion_get_tcp_pose_delegates():
    arm = MagicMock()
    arm.default_is_radian = False
    with patch("callfunc.Movement.xarm_func.get_tcp_pose", return_value=(0, [0.0] * 6)) as m:
        mot = ArmMotion(arm)
        code, pose = mot.get_tcp_pose()
    assert code == 0
    assert len(pose) == 6
    m.assert_called_once_with(arm, is_radian=None)


def test_arm_motion_move_to_pose_delegates():
    arm = MagicMock()
    with patch("callfunc.Movement.xarm_func.set_tcp_pose", return_value=0) as m:
        mot = ArmMotion(arm)
        assert mot.move_to_pose(x=1.0, wait=True) == 0
    m.assert_called_once_with(arm, x=1.0, wait=True)


def test_move_to_pose_module_delegates():
    arm = MagicMock()
    with patch("callfunc.Movement.xarm_func.set_tcp_pose", return_value=0) as m:
        assert move_to_pose(arm, z=100.0) == 0
    m.assert_called_once_with(arm, z=100.0)


def test_align_pixel_depth_translate_delegates():
    arm = MagicMock()
    rgb = {"fx": 600.0, "fy": 600.0, "ppx": 320.0, "ppy": 240.0}
    with patch(
        "callfunc.Movement.align_tcp_to_pixel_translate_only",
        return_value=(0, {"move_code": 0}),
    ) as m:
        code, info = align_pixel_depth_translate(arm, 100.0, 200.0, 500.0, rgb)
    assert code == 0
    m.assert_called_once()
    args, kwargs = m.call_args
    assert args[0] is arm
    assert args[1:5] == (100.0, 200.0, 500.0, rgb)


def test_align_pixel_depth_rotate_delegates():
    arm = MagicMock()
    rgb = {"fx": 600.0}
    with patch(
        "callfunc.Movement.align_tcp_to_pixel",
        return_value=(0, {"move_code": 0}),
    ) as m:
        code, _ = align_pixel_depth_rotate(arm, 10.0, 20.0, 0.5, rgb)
    assert code == 0
    m.assert_called_once()
    assert m.call_args[0][0] is arm
