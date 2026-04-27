# tcp_pose_runner.py

按配置 **顺序** 调用机械臂动作，``action`` 名称与 [`Movement.py`](Movement.py) 对外模块级函数一致（并保留 ``set_tcp_pose`` / ``get_tcp_pose`` 别名）。

## 依赖

- `xarm`（`XArmAPI`）
- 含 RealSense 的步骤另需 ``pyrealsense2`` 等（见 ``Movement`` 各函数说明）

## 配置结构

外层字典需包含步骤列表，键名任选其一：**`steps`**、**`instructions`**、**`sequence`**。

每项：

```python
{"action": "<ACTION_HANDLERS 的键名>", "params": {...}}
```

- `params` 与对应函数关键字一致；**不要**传 `arm`（运行器注入）。
- **`stop_on_error`**（默认 `True`）：任一步失败时中止后续步骤；失败步结果中带 **`abort_after`: True**。

## 支持的 ``action``（``ACTION_HANDLERS``）

与 ``from callfunc.Movement import ...`` 中同名函数一致：

| `action` | 说明 |
|----------|------|
| `set_tcp_pose` / `move_to_pose` | 基座笛卡尔运动；``params`` 同 ``set_position`` |
| `back_to_start_pose` | 回到 ``Movement.BACK_TO_START_POSE_PARAMS``；``params`` 可覆盖其中字段 |
| `get_tcp_pose` | 读 TCP；成功结果中带 ``pose`` |
| `move_along_optical_axis` | 沿相机光轴平移；结果中常带 ``data`` 字典 |
| `align_view_by_translation` | RealSense 单帧，平移对准像素 |
| `align_camera_to_pixel` | RealSense 单帧，旋转对准像素 |
| `align_pixel_depth_translate` | 像素 + 深度 + 内参，平移对准 |
| `align_pixel_depth_rotate` | 像素 + 深度 + 内参，旋转对准 |

## 主要接口

| 名称 | 说明 |
|------|------|
| `ACTION_HANDLERS` | `action` 字符串到可调用对象的映射 |
| `run_tcp_pose_plan(arm, plan)` | 每步返回 ``index``, ``action``, ``success``, ``code``；``get_tcp_pose`` 成功时有 ``pose``；返回 ``(code, dict)`` 的动作为 ``data`` |

## 样例字典

模块内 **`EXAMPLE_TCP_PLAN`**：依次演示 **`ACTION_HANDLERS` 全部动作**（``get_tcp_pose`` → ``set_tcp_pose`` → ``move_to_pose`` → ``back_to_start_pose`` → ``move_along_optical_axis`` → 各类 ``align_*`` → 再 ``get_tcp_pose``）。默认 ``stop_on_error=False``，无 RealSense 时视觉步会失败但不中断后续；占位内参见模块内 ``_EXAMPLE_RGB_INTRINSICS_1280X720``。复制后请按现场修改。

## 示例

```python
from callfunc.tcp_pose_runner import run_tcp_pose_plan

results = run_tcp_pose_plan(arm, {
    "steps": [
        {"action": "move_to_pose", "params": {"x": 300, "wait": True, "is_radian": False}},
        {"action": "get_tcp_pose", "params": {"is_radian": False}},
    ],
})
```

使用前请对臂执行 `motion_enable`、`set_mode(0)`、`set_state(0)`。

## 相关文档

[README_Movement.md](README_Movement.md)、[xarm_func.py.md](xarm_func.py.md)、[../README.md](../README.md)
