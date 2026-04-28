"""
按配置字典顺序执行 TCP / 视觉相关动作。

``action`` 与 [`Movement.py`](Movement.py) 中对外模块级函数名一致（首参均为 ``arm``，由运行器注入）；
另保留 ``set_tcp_pose`` / ``get_tcp_pose`` 与 ``xarm_func`` 命名兼容。

步骤项除 ``action`` / ``params`` 外可含 ``note``、``description`` 等说明字段，运行器不读取。
``run_tcp_pose_plan`` 默认在 ``steps`` **前后**各自动调用一次 ``return_to_initial_tcp_pose``（优先 ``callfunc/initial_tcp_pose.json``，否则 ``xarm_func.RETURN_TO_INITIAL_TCP_POSE_PARAMS``）；若计划**首步**或**末步**已是 ``return_to_initial_tcp_pose``，则在对应端不再重复插入。

``move_along_optical_axis``：若调用 ``run_tcp_pose_plan(..., pipeline=...)`` 并传入已 ``start()`` 的 ``rs.pipeline``，则步骤使用连续深度急停（阈值下限 100mm）；否则（默认）为**目标测距（mm）**闭环，**须**先 ``set_plan_depth_camera``，深度由 ``get_depth_frame`` 读取；详见 ``Movement.move_along_optical_axis`` 与 ``server/README.md``。开环固定位移请用 ``xarm_func.move_tcp_along_camera_optical_axis``。
``EXAMPLE_TCP_PLAN`` 覆盖其余 ``ACTION_HANDLERS`` 动作，默认 ``stop_on_error=False`` 便于缺 RealSense 时仍跑完 TCP 演示段。
"""

from __future__ import annotations

from typing import Any, Callable, Dict, List

from xarm.wrapper import XArmAPI

from .Movement import (
    align_camera_to_pixel,
    align_pixel_depth_rotate,
    align_pixel_depth_translate,
    align_view_by_translation,
    back_to_start_pose,
    move_along_optical_axis,
    move_to_pose,
    return_to_initial_tcp_pose,
)
from .xarm_func import get_tcp_pose, set_tcp_pose

__all__ = ["run_tcp_pose_plan", "ACTION_HANDLERS", "EXAMPLE_TCP_PLAN"]

# 供 ``align_pixel_depth_*`` 演示用的占位 RGB 内参（与 1280×720 比例一致；真机请换实测内参）。
_EXAMPLE_RGB_INTRINSICS_1280X720: Dict[str, Any] = {
    "fx": 1280.0 * 0.8,
    "fy": 1280.0 * 0.8,
    "ppx": (1280.0 - 1.0) * 0.5,
    "ppy": (720.0 - 1.0) * 0.5,
    "width": 1280,
    "height": 720,
    "model": "example_placeholder",
    "coeffs": [0.0, 0.0, 0.0, 0.0, 0.0],
}

# 覆盖 ``Movement`` / ``ACTION_HANDLERS`` 中全部可编排动作，供复制修改。
# ``stop_on_error=False``：无 RealSense 时 ``align_*`` 会失败，但不影响前后纯 TCP 步骤跑完。
EXAMPLE_TCP_PLAN: Dict[str, Any] = {
    "description": "演示 Movement 可调动作；请按现场改坐标/内参/深度",
    "stop_on_error": False,
    "steps": [
        {
            "note": "读当前 TCP",
            "action": "get_tcp_pose",
            "params": {"is_radian": False},
        },
        {
            "note": "xarm_func 命名：set_tcp_pose",
            "action": "set_tcp_pose",
            "params": {
                "x": 300.0,
                "y": 0.0,
                "z": 200.0,
                "roll": 180.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "is_radian": False,
                "speed": 100.0,
                "wait": True,
            },
        },
        {
            "note": "Movement 别名：move_to_pose（与 set_tcp_pose 等价）",
            "action": "move_to_pose",
            "params": {
                "x": 300.0,
                "y": 0.0,
                "z": 210.0,
                "roll": 180.0,
                "pitch": 0.0,
                "yaw": 0.0,
                "is_radian": False,
                "speed": 100.0,
                "wait": True,
            },
        },
        {
            "note": "回到 Movement.BACK_TO_START_POSE_PARAMS；params 可覆盖字典项",
            "action": "back_to_start_pose",
            "params": {},
        },
        {
            "note": "沿相机光轴平移（dry_run 只算不挪）",
            "action": "move_along_optical_axis",
            "params": {
                "distance_mm": 10.0,
                "backward": False,
                "dry_run": True,
                "speed": 50.0,
            },
        },
        {
            "note": "RealSense 单帧 + 仅平移对准；需相机；dry_run 降低风险",
            "action": "align_view_by_translation",
            "params": {
                "x": 640.0,
                "y": 360.0,
                "speed": 50.0,
                "wait": True,
                "dry_run": True,
            },
        },
        {
            "note": "RealSense 单帧 + 仅旋转对准；需相机",
            "action": "align_camera_to_pixel",
            "params": {"x": 640.0, "y": 360.0, "speed": 50.0, "wait": True},
        },
        {
            "note": "像素+深度(mm)+内参，平移对准（不取流）",
            "action": "align_pixel_depth_translate",
            "params": {
                "u": 640.0,
                "v": 360.0,
                "depth": 500.0,
                "rgb_intrinsics": _EXAMPLE_RGB_INTRINSICS_1280X720,
                "speed": 50.0,
                "wait": True,
                "dry_run": True,
            },
        },
        {
            "note": "像素+深度(mm)+内参，旋转对准（不取流）",
            "action": "align_pixel_depth_rotate",
            "params": {
                "u": 640.0,
                "v": 360.0,
                "depth": 500.0,
                "rgb_intrinsics": _EXAMPLE_RGB_INTRINSICS_1280X720,
                "speed": 50.0,
                "wait": True,
            },
        },
        {
            "note": "最后再读 TCP",
            "action": "get_tcp_pose",
            "params": {"is_radian": False},
        },
    ],
}

ACTION_HANDLERS: Dict[str, Callable[..., Any]] = {
    "set_tcp_pose": set_tcp_pose,
    "move_to_pose": move_to_pose,
    "back_to_start_pose": back_to_start_pose,
    "return_to_initial_tcp_pose": return_to_initial_tcp_pose,
    "get_tcp_pose": get_tcp_pose,
    "move_along_optical_axis": move_along_optical_axis,
    "align_view_by_translation": align_view_by_translation,
    "align_camera_to_pixel": align_camera_to_pixel,
    "align_pixel_depth_translate": align_pixel_depth_translate,
    "align_pixel_depth_rotate": align_pixel_depth_rotate,
}

_ALLOWED_ACTIONS = frozenset(ACTION_HANDLERS.keys())


def _take_steps(plan: Dict[str, Any]) -> List[Dict[str, Any]]:
    for key in ("steps", "instructions", "sequence"):
        if key in plan and plan[key] is not None:
            steps = plan[key]
            if not isinstance(steps, list):
                raise TypeError(f"plan['{key}'] must be a list")
            return steps
    raise KeyError("plan must contain non-empty 'steps', 'instructions', or 'sequence'")


def _edge_step_action(steps: List[Dict[str, Any]], *, which: str) -> Any:
    if not steps:
        return None
    step = steps[0] if which == "first" else steps[-1]
    if not isinstance(step, dict):
        return None
    return step.get("action")


def run_tcp_pose_plan(
    arm: XArmAPI,
    plan: Dict[str, Any],
    *,
    skip_pre_initial_return: bool = False,
    pipeline: Any = None,
) -> List[Dict[str, Any]]:
    """
    每次执行新计划时：若首步不是 ``return_to_initial_tcp_pose``，则默认先自动调用一次；再依次执行 ``steps``；若末步不是 ``return_to_initial_tcp_pose``，则在全部步骤执行完后（含中途因 ``stop_on_error`` 中止）再自动调用一次。

    :param arm: 已连接并使能的 ``XArmAPI`` 实例。
    :param plan: 支持键：
        - ``steps``（或 ``instructions`` / ``sequence``）：每项为 ``{"action": str, "params": {...}}``；
        - ``stop_on_error``：默认 ``True``；预置回初始位或任一步失败时是否中止后续步骤。
    :param skip_pre_initial_return: 为 ``True`` 时跳过本函数内的**开头**自动回位（供调用方已在外部执行过 ``return_to_initial_tcp_pose`` 时使用）；**末尾**自动回位仍按末步判断执行。
    :param pipeline: 若非 ``None``，则对每个 ``action`` 为 ``move_along_optical_axis`` 的步骤，在未显式传入 ``params["pipeline"]`` 时注入 ``pipeline=``（例如 ``server/main.py`` 传入 ``RealSenseRgbUdpDepth.pipeline``），以启用连续深度急停模式。

    ``action`` 合法取值见 ``ACTION_HANDLERS``（与 ``Movement`` 模块级 API 对齐，外加 ``set_tcp_pose``）。

    返回值：开头的自动回位（若有）为 ``index=-1``、``before_plan=True``；末尾自动回位（若有）为 ``index=-2``、``after_plan=True``；中间为 ``steps`` 各步的 ``index``/``action``/…。
    ``skip_pre_initial_return=True`` 且无开头自动回位时，第一条即 ``steps[0]`` 对应记录。

    - ``get_tcp_pose`` 成功时另有 ``pose``。
    - 返回 ``(code, dict)`` 的动作（如 ``move_along_optical_axis``、各类 ``align_*``）成功或失败时
      均可能带 ``data`` 字段承载第二项字典（与 ``xarm_func`` / ``Movement`` 一致）。
    - 仅返回整型 API 码的动作（``set_tcp_pose`` / ``move_to_pose`` / ``back_to_start_pose`` / ``return_to_initial_tcp_pose``）无 ``data``。
    """
    steps = _take_steps(plan)
    if not steps:
        raise ValueError("steps list is empty")

    stop_on_error = bool(plan.get("stop_on_error", True))
    results: List[Dict[str, Any]] = []

    if not skip_pre_initial_return and _edge_step_action(steps, which="first") != "return_to_initial_tcp_pose":
        init_code = int(return_to_initial_tcp_pose(arm))
        init_success = init_code == 0
        init_row: Dict[str, Any] = {
            "index": -1,
            "action": "return_to_initial_tcp_pose",
            "code": init_code,
            "success": init_success,
            "before_plan": True,
        }
        results.append(init_row)
        if not init_success and stop_on_error:
            init_row["abort_after"] = True
            return results

    for index, step in enumerate(steps):
        if not isinstance(step, dict):
            raise TypeError(f"step {index} must be a dict")

        action = step.get("action")
        if action not in _ALLOWED_ACTIONS:
            raise ValueError(
                f"step {index}: action must be one of {sorted(_ALLOWED_ACTIONS)}, got {action!r}"
            )

        params = dict(step.get("params") or {})
        params.pop("arm", None)
        if pipeline is not None and action == "move_along_optical_axis":
            params.setdefault("pipeline", pipeline)

        fn = ACTION_HANDLERS[action]
        raw: Any = fn(arm, **params)

        if isinstance(raw, tuple) and len(raw) == 2:
            code, payload = raw[0], raw[1]
            success = code == 0
            row: Dict[str, Any] = {
                "index": index,
                "action": action,
                "code": code,
                "success": success,
            }
            if isinstance(payload, dict):
                row["data"] = payload
            elif success:
                row["pose"] = payload
        else:
            code = int(raw)
            success = code == 0
            row = {
                "index": index,
                "action": action,
                "code": code,
                "success": success,
            }

        results.append(row)

        if not success and stop_on_error:
            row["abort_after"] = True
            break

    if _edge_step_action(steps, which="last") != "return_to_initial_tcp_pose":
        post_code = int(return_to_initial_tcp_pose(arm))
        post_success = post_code == 0
        post_row: Dict[str, Any] = {
            "index": -2,
            "action": "return_to_initial_tcp_pose",
            "code": post_code,
            "success": post_success,
            "after_plan": True,
        }
        results.append(post_row)

    return results
