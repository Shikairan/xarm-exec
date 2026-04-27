#!/usr/bin/env python3
"""
机械臂 + **RealSense**：子命令与 ``test_arm_cli.py`` 完全一致；本脚本在对准类子命令中
从相机采单帧对齐深度与内参（依赖 ``pyrealsense2``）。

- ``optical``：沿光轴平移（不强制开相机，与无相机版相同）。
- ``align`` / ``align_rotate`` / ``all``：调用 ``callfunc.camera_arm`` 中带 RealSense 的接口。

无相机、仅用占位深度与内参做几何验证时，请使用 ``test_arm_cli.py``。

示例::

    python callfunc/tests/test_camera_arm_cli.py --ip 192.168.1.198 align --x 320 --y 240
    python callfunc/tests/test_camera_arm_cli.py --ip 192.168.1.198 all --x 800 --y 600
"""

from __future__ import annotations

import sys
from pathlib import Path

_TESTS_DIR = Path(__file__).resolve().parent
if str(_TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(_TESTS_DIR))

from camera_arm_cli_common import main_entry

if __name__ == "__main__":
    main_entry(use_realsense=True)
