#!/usr/bin/env python3
"""
机械臂 CLI：**不连接 RealSense**；子命令与 ``test_camera_arm_cli.py`` 一致。

- ``optical``：沿光轴平移（仅依赖当前 TCP 位姿）。
- ``align`` / ``align_rotate`` / ``all``：使用与相机版相同的 ``--x`` / ``--y`` / ``--tx`` / ``--ty`` / ``--tz`` 等参数，
  但不打开摄像头，内部采用占位 RGB 内参与默认深度 ``0.5 m`` 调用几何对准，**仅用于无相机环境下的链路验证**，
  非真实像素-深度测量。

有 RealSense 时请使用 ``test_camera_arm_cli.py``。

示例::

    python callfunc/tests/test_arm_cli.py --ip 192.168.1.198 optical --distance-mm 30
    python callfunc/tests/test_arm_cli.py --ip 192.168.1.198 all --x 800 --y 600
"""

from __future__ import annotations

import sys
from pathlib import Path

_TESTS_DIR = Path(__file__).resolve().parent
if str(_TESTS_DIR) not in sys.path:
    sys.path.insert(0, str(_TESTS_DIR))

from camera_arm_cli_common import main_entry

if __name__ == "__main__":
    main_entry(use_realsense=False)
