# callfunc 使用说明

本目录封装 **Intel RealSense** 读内参、**xArm** 笛卡尔接口，以及 **眼在手上** 时将「像素 + 深度」变换到机械臂 **基座坐标系** 的简化几何链路（验证用）。

各 Python 文件的独立说明见 **[doc/](doc/README.md)**（命名为与源文件对应，如 `camera.py` → `doc/camera.py.md`）。

真机联调可按顺序执行的命令清单见 **[tests/plan.md](tests/plan.md)**。

## 依赖

| 组件 | 用途 |
|------|------|
| `numpy` | `vision_geometry` 矩阵运算 |
| `xarm`（xArm-Python-SDK） | 机械臂通信；建议在 SDK 目录执行：`pip install -e .` |
| `pyrealsense2` | RealSense 相机（可选） |

确保机械臂与电脑在同一网段；使用前对臂执行 `motion_enable`、`set_mode(0)`、`set_state(0)`（与官方示例一致）。

在 **`server/main.py` 等已 `set_plan_depth_camera(RealSenseRgbUdpDepth)` 的进程**中，`Movement` 的 `align_view_by_translation`、`align_camera_to_pixel`、`move_along_optical_axis`（**未**传入 `pipeline` 时）会复用该机的**单条** RealSense pipeline（对齐到彩色后的深度 + 内参），不会在 `callfunc/camera` 中再开独立流。若调用 `move_along_optical_axis(..., pipeline=<已 start() 的 rs.pipeline>)`，则为连续位移 + 深度阈值急停（有效阈值不低于 100mm），且不依赖 `set_plan_depth_camera`。

「连续光轴 + 深度阈值急停」实现为 [`callfunc/continuous_optical_depth_stop.py`](continuous_optical_depth_stop.py)；命令行入口见 [`test-tool/continuous_optical_depth_stop.py`](../test-tool/continuous_optical_depth_stop.py)。

## 运行位置

在仓库根目录（包含 `callfunc` 与 `xArm-Python-SDK` 的那一层）执行命令，例如：

```bash
cd /path/to/xarm   # 你的工程根目录
```

---

## 1. 相机内参（RealSense）

**默认不填分辨率**：由设备选择当前默认流，启动后从 `active_profile` 读取 **实际宽高** 与内参。需要固定某一档时再传 `width` / `height`（须同时指定）。

```bash
python -m callfunc.camera -h
python -m callfunc.camera
python -m callfunc.camera -W 1280 -H 720
python -m callfunc.camera --json
```

编程调用：

```python
from callfunc.camera import get_realsense_intrinsics

# 设备默认分辨率
code, data = get_realsense_intrinsics()
# 或锁定 640x480@30
# code, data = get_realsense_intrinsics(width=640, height=480, fps=30)
if code == 0:
    rgb = data["rgb"]   # 含与当前流一致的 width, height, fx, fy, ...
    w, h = data["color_width"], data["color_height"]
```

---

## 2. 机械臂 TCP 位姿与运动

需已安装 `xarm` 包。

```python
from callfunc.xarm_func import XArmAPI, get_tcp_pose, set_tcp_pose, pixel_to_base_live

arm = XArmAPI("192.168.1.xxx")
arm.motion_enable(enable=True)
arm.set_mode(0)
arm.set_state(0)

code, pose = get_tcp_pose(arm, is_radian=False)
# pose: [x, y, z(mm), roll, pitch, yaw]

code = set_tcp_pose(arm, x=300, y=0, z=200, roll=180, pitch=0, yaw=0,
                    is_radian=False, speed=100, wait=True)
```

### 顺序执行 TCP 指令（`tcp_pose_runner`）

用字典描述多步 **`set_tcp_pose`** / **`get_tcp_pose`**，按列表顺序执行（顶层键 **`steps`**，也可用 **`instructions`** / **`sequence`**）。

```python
from callfunc.xarm_func import XArmAPI
from callfunc.tcp_pose_runner import run_tcp_pose_plan

arm = XArmAPI("192.168.1.xxx")
arm.motion_enable(enable=True)
arm.set_mode(0)
arm.set_state(0)

plan = {
    "steps": [
        {"action": "set_tcp_pose", "params": {"x": 300, "y": 0, "z": 200, "wait": True, "is_radian": False}},
        {"action": "get_tcp_pose", "params": {"is_radian": False}},
    ],
    "stop_on_error": True,
}

results = run_tcp_pose_plan(arm, plan)
for row in results:
    print(row)   # index, action, success, code；get 成功时有 pose；中途失败且 stop_on_error 时有 abort_after
```

- **`params`** 中与 [`set_tcp_pose`](callfunc/xarm_func.py) / [`get_tcp_pose`](callfunc/xarm_func.py) 一致；不要传 `arm`。
- **`stop_on_error`**（默认 `True`）：某步 `code != 0` 时中止后续步骤，并在该步结果上置 **`abort_after`: True**。

---

## 3. 像素 + 深度 → 基座坐标（眼在手上简化模型）

核心模块：`vision_geometry`

- 深度建议：**align depth to color**，再用 **RGB 内参** 与 `(u, v)` 反投影。
- `t_cam_origin_in_tcp_mm`：相机光心在 **TCP 坐标系**下的位置（毫米），验证阶段可粗略估计；旋转默认 **相机轴与 TCP 轴对齐**（`R_cam_in_tcp = I`）。
- TCP 姿态转旋转矩阵约定：**R = Rz(yaw)·Ry(pitch)·Rx(roll)**（固定轴，与 UFACTORY 常用 RPY 一致）。

```python
from callfunc.vision_geometry import pixel_to_base

code, out = pixel_to_base(
    u=320.0,
    v=240.0,
    depth=0.5,                    # 若深度来自 RealSense get_distance，单位为米
    rgb_intrinsics=data["rgb"],    # 与上图分辨率一致
    tcp_pose=pose,                # get_tcp_pose 返回值
    t_cam_origin_in_tcp_mm=[0.0, 0.0, 50.0],
    tcp_pose_is_radian=False,
    depth_unit="m",
)
if code == 0:
    P_cam_mm = out["P_cam_mm"]
    P_base_mm = out["P_base_mm"]
```

若深度已是毫米：`depth_unit="mm"`。

一步从机械臂读取当前 TCP 再计算：

```python
code, out = pixel_to_base_live(
    arm, u, v, depth_m, rgb_intrinsics,
    t_cam_origin_in_tcp_mm=[0, 0, 50],
    depth_unit="m",
)
```

单帧取 **对齐深度 + 与之一致的 RGB/深度内参**（推荐，只开一次流）：

```python
from callfunc.camera import get_aligned_depth_and_intrinsics

code, pack = get_aligned_depth_and_intrinsics(int(u), int(v))
# code==0: pack["depth_m"], pack["rgb"], pack["color_width"], pack["color_height"]
```

仅取深度（默认同样用设备选中的分辨率）：

```python
from callfunc.camera import get_aligned_depth_at_pixel

dc, z_m = get_aligned_depth_at_pixel(int(u), int(v))
```

---

## 4. 命令行验证脚本 `exec_xarm`

将「相机 +（可选）机械臂」串成一条演示；详细参数见 `-h`。

```bash
python -m callfunc.exec_xarm -h
```

**无机械臂、无相机（仅数学链路自测）：**

```bash
python -m callfunc.exec_xarm --mock-arm --offline --depth-m 0.5
```

**接真实机械臂 + RealSense（单帧对齐深度 + 读内参）：**

```bash
python -m callfunc.exec_xarm --ip 192.168.1.xxx --camera --u 320 --v 240 --tx 0 --ty 0 --tz 50
```

**接机械臂，深度用手动值（米），仍需读一次相机内参（默认设备分辨率，无需手写宽高）：**

```bash
python -m callfunc.exec_xarm --ip 192.168.1.xxx --depth-m 0.8
```

可选 **`--width` / `--height` / `--fps`**：同时指定则锁定该档；省略则交 RealSense 固件选择默认档（与 `python -m callfunc.camera` 不加 `-W/-H` 行为一致）。

说明：

- `exec_xarm` 若检测到仓库内的 `xArm-Python-SDK` 目录，会自动把它加入 `sys.path`，便于未 `pip install xarm` 时也能跑脚本；**在自己代码里**仍建议正式安装 `xarm`。
- `--offline` 与 `--camera` 互斥；`--offline` 使用占位内参（未指定宽高时占位为 640×480），仅用于无硬件调试。
- 未指定 `--camera` 或 `--depth-m` 时，脚本会用占位深度 **1.0 m** 并打印提示。
- JSON 输出中含 **`camera_stream`**（解析后的 `color_width` / `color_height` / `fps` 等）。

---

## 5. 几何自检

```bash
python callfunc/vision_geometry.py
```

应输出 `vision_geometry self-check ok`。

---

## 重要提示

- 当前链路为 **简化验证**：手眼旋转近似为单位阵、平移靠目测，**不适合高精度抓取**；量产请做手眼标定并填入 `R_cam_in_tcp` 与精确平移。
- **分辨率**：`(u,v)`、深度、内参须对应同一成像分辨率；默认由设备给出当前档，脚本会打印 / 写出 `camera_stream`。若手动锁定 `--width/--height`，须与设备支持的档位一致。
- **单位**：机械臂 TCP 位置为 **mm**；RealSense `get_distance` 多为 **米**，调用 `pixel_to_base` 时用 `depth_unit="m"` 或在传入前换算。
