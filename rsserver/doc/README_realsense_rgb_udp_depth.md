# RealSenseRgbUdpDepth（`realsense_rgb_udp_depth.py`）

在 RGB 经 UDP（MPEG-TS / H.264）推流的同时，于**同一 Python 进程**内读取深度图（`numpy` 数组）。

## 依赖

- `pyrealsense2`
- `numpy`
- 系统已安装可执行文件 `ffmpeg`

## 功能概要

| 能力 | 说明 |
|------|------|
| 初始化 | 仅需传入 UDP 输出地址，例如 `udp://192.168.1.193:18080/`（与 ffmpeg 一致，建议保留末尾 `/`）。 |
| 选相机 | 自动枚举设备；多机时可设环境变量 `REALSENSE_SERIAL`，否则按序列号字典序取第一台。 |
| RGB | 后台线程将 1280×720 BGR @ 30fps 送入 ffmpeg，编码为 `libx264` + `mpegts` 后推到指定 UDP。 |
| 深度 | `get_depth_frame()` 非阻塞取最新帧拷贝；`get_depth_blocking()` 阻塞直到新一帧深度。 |
| 标定 | `get_depth_scale()` 返回米/深度单位，便于换算距离。 |
| 内参 | `start()` 成功后保存 **彩色** 与 **深度** 两路传感器在当前分辨率下的内参（`get_intrinsics()` / `get_color_intrinsics()` / `get_depth_intrinsics()`）；`stop()` 后清空为 `None`。 |

## 流规格（与 `auto_dual_realsense_test.py` 对齐）

- 彩色：`1280×720`，`bgr8`，30 fps  
- 深度：`1280×720`，`z16`，30 fps  

## 使用示例

将 `rsserver` 目录加入 `PYTHONPATH`，或在 `rsserver` 目录下执行：

```python
from realsense_rgb_udp_depth import RealSenseRgbUdpDepth

UDP = "udp://192.168.1.193:18080/"

with RealSenseRgbUdpDepth(UDP) as cam:
    intr = cam.get_intrinsics()
    assert intr is not None
    print(intr["color"]["fx"], intr["depth"]["ppx"])
    d = cam.get_depth_blocking()
    if d is not None:
        h, w = d.shape
        center_mm = int(d[h // 2, w // 2])
        meters = center_mm * cam.get_depth_scale()
        print(h, w, center_mm, meters)
```

手动控制启停：

```python
cam = RealSenseRgbUdpDepth("udp://192.168.1.193:18080/")
try:
    cam.start()
    d = cam.get_depth_frame()  # 可能为 None，直到首帧就绪
finally:
    cam.stop()
```

## 多相机

```bash
export REALSENSE_SERIAL=你的序列号
python your_script.py
```

## 测试

在连接 RealSense 且目标机可达时，于仓库内执行：

```bash
cd /path/to/shikairan/rsserver
python -m pytest tests/test_realsense_rgb_udp_depth.py -v
```

默认会向 `udp://192.168.1.193:18080/` 推流并断言能取到深度。可通过环境变量覆盖 UDP：

```bash
export REALSENSE_UDP_PUSH=udp://192.168.1.193:18080/
python -m pytest tests/test_realsense_rgb_udp_depth.py -v
```

无相机或未安装依赖时，相关用例会自动跳过。

## 架构说明

仅**一个**采集线程调用 `pipeline.wait_for_frames()`，避免多线程争用 pipeline；每帧将彩色写入 ffmpeg，将深度写入带锁缓冲并通知 `get_depth_blocking()` 的等待者。

## 限制

- 深度接口为进程内 API；其他进程需自行包一层 RPC/HTTP。  
- UDP 丢包、对端防火墙与 ffmpeg 崩溃不在本模块处理范围内。
