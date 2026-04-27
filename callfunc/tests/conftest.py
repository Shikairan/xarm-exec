"""无 xArm SDK 时为 ``xarm`` 注入桩，便于仅依赖 numpy 的几何/单测能完成收集与导入。"""

from __future__ import annotations

import sys
import types

if "xarm.wrapper" not in sys.modules:
    try:
        import xarm.wrapper  # noqa: F401
    except ModuleNotFoundError:
        _wrapper = types.ModuleType("xarm.wrapper")

        class _StubXArmAPI:
            pass

        _wrapper.XArmAPI = _StubXArmAPI
        _xarm = types.ModuleType("xarm")
        _xarm.wrapper = _wrapper  # type: ignore[attr-defined]
        sys.modules["xarm"] = _xarm
        sys.modules["xarm.wrapper"] = _wrapper
