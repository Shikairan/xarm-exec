# xarm_func.py

对 xArm-Python-SDK 的薄封装：**TCP 笛卡尔**读/写，以及结合视觉的 **`pixel_to_base_live`**。

## 依赖

- `numpy`
- `xarm`（对 `xArm-Python-SDK` 执行 `pip install -e .`）

## 主要导出

| 符号 | 说明 |
|------|------|
| `XArmAPI` | 官方 SDK 入口类 |
| `get_tcp_pose(arm, is_radian=None)` | 等价 `get_position`，返回 `(code, [x,y,z,r,p,y])`，位置 mm |
| `set_tcp_pose(arm, ...)` | 等价 `set_position`，基座笛卡尔运动 |
| `pixel_to_base_live(...)` | 先 `get_tcp_pose`，再调用 `vision_geometry.pixel_to_base` |

## 使用前

机械臂上电、与电脑互通；执行 `motion_enable(True)`、`set_mode(0)`、`set_state(0)`。

## 相关文档

官方 API 码：[xArm-Python-SDK/doc/api/xarm_api_code.md](../../xArm-Python-SDK/doc/api/xarm_api_code.md)

眼在手几何假设见 [vision_geometry.py.md](vision_geometry.py.md)；顺序执行多步 TCP 指令见 [tcp_pose_runner.py.md](tcp_pose_runner.py.md)。

绑定 `XArmAPI` 后的少参封装与 `ArmMotion` 类见 [README_Movement.md](README_Movement.md)。

[../README.md](../README.md)
