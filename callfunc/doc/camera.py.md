# camera.py

Intel RealSense 辅助模块：读取 RGB/深度内参、对齐深度采样。

## 依赖

- `pyrealsense2`

## 主要接口

| 函数 | 说明 |
|------|------|
| `get_realsense_intrinsics(width=None, height=None, fps=None, serial=None)` | 启动管道，读取当前（或锁定）分辨率下的 RGB/Depth 内参；默认宽高为 `None` 时由设备自动选档，返回中含 `color_width`、`color_height`、`fps` 等。 |
| `get_aligned_depth_at_pixel(u, v, ...)` | 对齐到彩色图后读取 `(u,v)` 深度（米）。 |
| `get_aligned_depth_and_intrinsics(u, v, ...)` | **单次开流**：对齐深度 + 与流一致的 RGB/Depth 内参及分辨率。 |

内部 `_enable_depth_color_streams`：宽高均为 `None` 时使用 `0,0` 通配符交由固件选择分辨率。

## 命令行

```bash
python -m callfunc.camera -h
python -m callfunc.camera --json
```

## 相关文档

仓库内总览见 [../README.md](../README.md)。
