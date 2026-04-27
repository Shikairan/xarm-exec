# UDP 拉流 + YOLO

[`udp_yolo_receiver.py`](udp_yolo_receiver.py) 从 UDP 读取与 [`../rsserver/realsense_rgb_udp_depth.py`](../rsserver/realsense_rgb_udp_depth.py) 推送一致的 **MPEG-TS / H.264** 流，按 **`--infer-interval`（默认 5 秒）** 对当前帧跑一次 Ultralytics YOLO，结果写入一个 JSON。

## 依赖

```bash
pip install ultralytics opencv-python-headless numpy
```

系统需具备 H.264 解码能力（OpenCV 通常依赖 FFmpeg）。

## 运行

推流端先启动 `RealSenseRgbUdpDepth`（或等价 ffmpeg），再在接收机执行：

```bash
cd /path/to/shikairan
python yolo/udp_yolo_receiver.py --udp-url udp://192.168.1.193:18080/ -o yolo_detections.json
```

常用参数：

| 参数 | 说明 |
|------|------|
| `--infer-interval` | 两次 YOLO 之间的秒数（默认 `5`） |
| `--weights` | 权重，默认 `yolov8n.pt` |
| `--conf` | 置信度阈值 |
| `--device` | `cpu` 或 GPU 序号 |
| `--max-infers` | 推理若干次后退出（调试用） |

`Ctrl+C` 结束时会 **仍然写出** 已累计的 JSON。

## JSON 结构

顶层为 `meta` + `frames`。`frames[]` 中每一项对应一次推理（按间隔触发），含 `detections`（`class_id`、`class_name`、`confidence`、`xyxy`）。
