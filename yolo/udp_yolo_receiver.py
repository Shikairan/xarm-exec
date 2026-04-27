#!/usr/bin/env python3
"""
从 UDP 拉取与 ``rsserver/realsense_rgb_udp_depth.RealSenseRgbUdpDepth`` 兼容的 MPEG-TS(H.264) 流，
按固定时间间隔对 **当前帧** 运行 Ultralytics YOLO，将结果累积写入一个 JSON 文件。

依赖::

    pip install ultralytics opencv-python-headless numpy

用法示例::

    python yolo/udp_yolo_receiver.py --udp-url udp://192.168.1.193:18080/ -o out.json

与推流端分辨率一致时为 1280×720；``--infer-interval`` 默认 5 秒做一次识别。
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any, Dict, List, Optional


def _boxes_to_detections(r: Any) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    names = getattr(r, "names", None) or {}
    boxes = getattr(r, "boxes", None)
    if boxes is None or len(boxes) == 0:
        return out
    xyxy = boxes.xyxy.cpu().tolist()
    conf = boxes.conf.cpu().tolist()
    cls = boxes.cls.cpu().tolist()
    for i in range(len(xyxy)):
        cid = int(cls[i])
        out.append(
            {
                "class_id": cid,
                "class_name": str(names.get(cid, str(cid))),
                "confidence": float(conf[i]),
                "xyxy": [float(x) for x in xyxy[i]],
            }
        )
    return out


def _write_json(path: Path, payload: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="UDP MPEG-TS 拉流 + 周期性 YOLO + JSON")
    parser.add_argument(
        "--udp-url",
        default="udp://192.168.1.193:18080/",
        help="OpenCV 拉流地址，需与推流端 ffmpeg udp 目标一致",
    )
    parser.add_argument("--weights", default="yolov8n.pt", help="Ultralytics 权重路径")
    parser.add_argument("-o", "--output", default="yolo_detections.json", help="输出 JSON 路径")
    parser.add_argument("--device", default="cpu", help="推理设备，如 cpu 或 0")
    parser.add_argument("--conf", type=float, default=0.25, help="置信度阈值")
    parser.add_argument(
        "--infer-interval",
        type=float,
        default=5.0,
        metavar="SEC",
        help="每隔多少秒对当前帧做一次 YOLO（默认 5）",
    )
    parser.add_argument("--max-infers", type=int, default=None, help="最多推理次数后退出；默认不限制")
    args = parser.parse_args(argv)

    try:
        import cv2
        from ultralytics import YOLO
    except ImportError as e:
        print("缺少依赖:", e, file=sys.stderr)
        print("请执行: pip install ultralytics opencv-python-headless numpy", file=sys.stderr)
        return 1

    out_path = Path(args.output)
    frames_out: List[Dict[str, Any]] = []
    meta: Dict[str, Any] = {
        "udp_url": args.udp_url,
        "weights": args.weights,
        "infer_interval_sec": float(args.infer_interval),
        "conf": float(args.conf),
        "device": args.device,
        "stream_width": None,
        "stream_height": None,
        "total_frames_read": 0,
        "total_infers": 0,
    }

    cap = cv2.VideoCapture(args.udp_url, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        print("无法打开 UDP 流:", args.udp_url, file=sys.stderr)
        return 2

    model = YOLO(args.weights)
    last_infer_t = 0.0
    infer_count = 0
    frame_index = 0
    last_frame: Optional[Any] = None

    payload: Dict[str, Any] = {"meta": meta, "frames": frames_out}

    try:
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            meta["total_frames_read"] = meta.get("total_frames_read", 0) + 1
            h, w = frame.shape[:2]
            meta["stream_width"] = int(w)
            meta["stream_height"] = int(h)
            last_frame = frame
            frame_index += 1

            now = time.monotonic()
            if now - last_infer_t < float(args.infer_interval):
                continue
            last_infer_t = now

            results = model.predict(
                last_frame,
                conf=float(args.conf),
                device=args.device,
                verbose=False,
            )
            r0 = results[0]
            detections = _boxes_to_detections(r0)
            frames_out.append(
                {
                    "index": infer_count,
                    "video_frame_index": frame_index,
                    "wall_time_unix": time.time(),
                    "monotonic_ts": now,
                    "detections": detections,
                }
            )
            infer_count += 1
            meta["total_infers"] = infer_count

            if args.max_infers is not None and infer_count >= int(args.max_infers):
                break
    except KeyboardInterrupt:
        pass
    finally:
        meta["total_frames_processed"] = meta.get("total_frames_read", 0)
        try:
            cap.release()
        except Exception:
            pass
        try:
            _write_json(out_path, payload)
        except OSError as e:
            print("写入 JSON 失败:", e, file=sys.stderr)
            return 3

    print("已写入", out_path, "推理次数:", len(frames_out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
