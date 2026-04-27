# exec_xarm.py

命令行脚本：眼在手上链路验证——像素 `(u,v)` + 深度 + 内参 + TCP 位姿 + 手眼近似平移 → 基座系下的 `P_cam_mm` / `P_base_mm`。

## 依赖

- `numpy`、`xarm`（或在仓库根目录旁放置 `xArm-Python-SDK`，脚本会自动加入 `sys.path`）
- 使用 RealSense 分支时需 `pyrealsense2`

## 运行位置

在包含 `callfunc` 与（可选）`xArm-Python-SDK` 的仓库根目录：

```bash
python -m callfunc.exec_xarm -h
python -m callfunc.exec_xarm --mock-arm --offline --depth-m 0.5
python -m callfunc.exec_xarm --ip 192.168.1.xxx --camera --u 320 --v 240
```

## 常用参数要点

- `--mock-arm`：不连机械臂，用 `--mock-tcp-pose` 代替真实 `get_tcp_pose`
- `--offline`：无相机，占位内参（勿与 `--camera` 同用）
- `--camera`：单次开流取对齐深度 + 内参（默认设备分辨率，无需手写宽高）
- `--width` / `--height`：可选，同时省略则设备默认；须成对指定或成对省略
- `--depth-m`：手动深度（米），此时仍会读一次相机内参（除非 `--offline`）
- `--tx` / `--ty` / `--tz`：相机光心在 TCP 系下的平移（mm），验证用手眼近似
- `--json`：结构化输出；含 `camera_stream` 等字段

几何约定见 [vision_geometry.py.md](vision_geometry.py.md)。

## 相关文档

[../README.md](../README.md)
