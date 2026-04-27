"""
推流到 192.168.1.193（可配置）时仍能获取深度的集成测试。

运行（需在 rsserver 目录下或设置 PYTHONPATH 包含 rsserver）::

    cd rsserver && python -m pytest tests/test_realsense_rgb_udp_depth.py -v

环境变量：

- REALSENSE_UDP_PUSH：UDP 目标，默认 udp://192.168.1.193:18080/
- REALSENSE_SERIAL：多相机时指定序列号
"""

from __future__ import annotations

import os
import shutil
import sys
from pathlib import Path

import pytest

RSSERVER_DIR = Path(__file__).resolve().parent.parent
if str(RSSERVER_DIR) not in sys.path:
    sys.path.insert(0, str(RSSERVER_DIR))

try:
    from realsense_rgb_udp_depth import (  # noqa: E402
        RealSenseRgbUdpDepth,
        _list_device_serials,
    )
except ImportError:
    RealSenseRgbUdpDepth = None  # type: ignore[misc, assignment]

    def _list_device_serials():  # type: ignore[misc]
        return []


pytestmark = pytest.mark.skipif(
    RealSenseRgbUdpDepth is None,
    reason="无法导入 realsense_rgb_udp_depth（需安装 pyrealsense2、numpy）",
)

DEFAULT_UDP_PUSH = "udp://192.168.1.193:18080/"


def _ffmpeg_available() -> bool:
    return shutil.which("ffmpeg") is not None


def _realsense_available() -> bool:
    try:
        return len(_list_device_serials()) > 0
    except Exception:
        return False


needs_hardware = pytest.mark.skipif(
    not _realsense_available(),
    reason="未检测到 RealSense 设备",
)
needs_ffmpeg = pytest.mark.skipif(
    not _ffmpeg_available(),
    reason="系统 PATH 中未找到 ffmpeg",
)


def test_invalid_udp_raises():
    with pytest.raises(ValueError, match="udp://"):
        RealSenseRgbUdpDepth("")
    with pytest.raises(ValueError, match="udp://"):
        RealSenseRgbUdpDepth("rtp://127.0.0.1:5000")


@needs_hardware
@needs_ffmpeg
def test_depth_while_pushing_to_193():
    """向 192.168.1.193 推 UDP 流的同时读取多帧深度。"""
    udp = os.environ.get("REALSENSE_UDP_PUSH", DEFAULT_UDP_PUSH).strip()
    if "REALSENSE_UDP_PUSH" not in os.environ:
        assert "192.168.1.193" in udp, "未设置 REALSENSE_UDP_PUSH 时默认应对 192.168.1.193 推流"

    cam = RealSenseRgbUdpDepth(udp)
    try:
        cam.start()
        assert cam.get_depth_scale() > 0

        d1 = cam.get_depth_blocking()
        assert d1 is not None
        assert d1.shape == (720, 1280)
        assert d1.dtype == "uint16"

        d2 = cam.get_depth_blocking()
        assert d2 is not None
        assert d2.shape == (720, 1280)

        d_poll = cam.get_depth_frame()
        assert d_poll is not None
        assert d_poll.shape == (720, 1280)
    finally:
        cam.stop()


@needs_hardware
@needs_ffmpeg
def test_context_manager_push_and_depth():
    udp = os.environ.get("REALSENSE_UDP_PUSH", DEFAULT_UDP_PUSH)
    with RealSenseRgbUdpDepth(udp) as cam:
        depth = cam.get_depth_blocking()
        assert depth is not None
        cy, cx = depth.shape[0] // 2, depth.shape[1] // 2
        _ = int(depth[cy, cx])
