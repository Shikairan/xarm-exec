# Movement.py 与 ArmMotion

在 [`xarm_func.py`](../xarm_func.py) 之上提供**绑定机械臂实例**的门面类，以及少量**少参数**的模块级函数。

## 依赖与前置

- `xarm`、`numpy`；含 RealSense 单帧的接口另需 `pyrealsense2`（见各函数说明）。
- 机械臂上电、网络可达；执行 `motion_enable(True)`、`set_mode(0)`、`set_state(0)` 后再运动。

更多背景见 [xarm_func.py.md](xarm_func.py.md)、[vision_geometry.py.md](vision_geometry.py.md)。

## 简单调用（三档）

| 场景 | 模块级函数 | `ArmMotion` 方法 |
|------|------------|------------------|
| **位姿**（基座笛卡尔） | `move_to_pose(arm, x=..., y=..., roll=..., ...)` | `motion.move_to_pose(...)` |
| **固定待机位** | `back_to_start_pose(arm, **可选覆盖)` | `motion.back_to_start_pose(...)` |
| **仅像素**（RealSense 单帧取深度+内参） | `align_view_by_translation(arm, x, y)`（平移对准）或 `align_camera_to_pixel(arm, x, y)`（旋转对准） | `align_view_by_translation` / `align_camera_to_pixel` |
| **像素 + 深度 + RGB 内参**（调用方自备，不取流） | `align_pixel_depth_translate(...)` / `align_pixel_depth_rotate(...)` | 同名方法 |

沿光轴平移：`move_along_optical_axis(arm, distance_mm)` 或 `motion.move_along_optical_axis(distance_mm)`。

回到固定待机位：`back_to_start_pose(arm)` / `motion.back_to_start_pose()`；默认位姿字典为模块常量 **`BACK_TO_START_POSE_PARAMS`**（可按现场修改）；调用时传入的 `**kwargs` 会覆盖字典中对应键。

## ArmMotion 用法

```python
from xarm.wrapper import XArmAPI
from callfunc.Movement import ArmMotion, DEFAULT_T_CAM_ORIGIN_IN_TCP_MM

arm = XArmAPI("192.168.1.198")
# ... motion_enable / set_mode / set_state ...

motion = ArmMotion(arm, default_t_cam_mm=DEFAULT_T_CAM_ORIGIN_IN_TCP_MM)

code = motion.move_to_pose(x=300, y=0, z=400, roll=3.14, speed=50, wait=True)

code, info = motion.align_view_by_translation(320, 240)  # RealSense

code, info = motion.align_pixel_depth_translate(
    320, 240, depth_mm, rgb_intr_dict
)  # 深度单位与 align_tcp_to_pixel_translate_only 一致，默认 mm
```

`default_t_cam_mm` 为眼在手上时相机光心在 TCP 系下的平移 (mm)，可按标定修改。

## 可执行接口一览

以下均为「可触发机械臂运动」或「读位姿」的入口；返回码含义见 xArm SDK 文档。

### 模块级（`from callfunc.Movement import ...`）

| 符号 | 作用 | RealSense |
|------|------|-----------|
| `move_to_pose` | 笛卡尔 `set_position` | 否 |
| `back_to_start_pose` | 按 `BACK_TO_START_POSE_PARAMS` 回待机位（`kwargs` 可覆盖） | 否 |
| `BACK_TO_START_POSE_PARAMS` | 待机位参数字典，可编辑后供 `back_to_start_pose` 使用 | 否 |
| `move_along_optical_axis` | 沿相机光轴平移 | 否 |
| `align_view_by_translation` | 姿态不变，平移对准像素 | 是 |
| `align_camera_to_pixel` | 位置不变，旋转光轴对准像素 | 是 |
| `align_pixel_depth_translate` | 平移对准，深度/内参由参数传入 | 否 |
| `align_pixel_depth_rotate` | 旋转对准，深度/内参由参数传入 | 否 |

### `ArmMotion` 方法

| 方法 | 说明 |
|------|------|
| `move_to_pose` / `set_tcp_pose` | 与 `xarm_func` 一致 |
| `back_to_start_pose` | 使用 `BACK_TO_START_POSE_PARAMS` 调用 `move_to_pose` |
| `get_tcp_pose` | 读当前 TCP |
| `pixel_to_base_live` | 当前 TCP + 像素/深度/内参 → 基座点 |
| `move_tcp_along_camera_optical_axis` | 沿光轴平移（底层） |
| `move_along_optical_axis` | 同上，默认 `speed=50` 等便捷默认 |
| `align_tcp_to_pixel` / `align_tcp_to_pixel_translate_only` | 显式深度 + 内参 |
| `align_tcp_to_pixel_from_realsense` / `align_tcp_to_pixel_translate_only_from_realsense` | 单帧 RealSense |
| `align_view_by_translation` / `align_camera_to_pixel` | 与模块级同名便捷一致 |
| `align_pixel_depth_translate` / `align_pixel_depth_rotate` | 像素+深度+内参两档 |

`ArmMotion.arm` 只读属性为绑定的 `XArmAPI`。

## 与 `xarm_func` 的关系

- 实现逻辑均在 [`xarm_func.py`](../xarm_func.py)；`Movement` **不复制算法**。
- 未使用 `ArmMotion` 时，仍可 `from callfunc.xarm_func import set_tcp_pose, ...` 并每次传入 `arm`。

[../README.md](../README.md)
