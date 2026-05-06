"""
连接 RealSense + xArm，检测 Charuco 后按键保存样本，写出 samples.json。
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional

# 允许从任意 cwd 运行：python /path/to/capture_cli.py
_ROOT = Path(__file__).resolve().parent
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

import cv2
import numpy as np
from xarm.wrapper import XArmAPI

from detect_charuco import (
    estimate_board_pose,
    load_board_yaml,
    rvec_tvec_to_Rt,
)
from realsense_capture import RealSenseEye2Hand
from robot_pose import tcp_pose_to_T_base_gripper

SAMPLES_SCHEMA = "eye2hand-samples/v1"


def _read_tcp(arm: XArmAPI, is_radian: bool) -> List[float]:
    code, pose = arm.get_position(is_radian=is_radian)
    if code != 0 or pose is None or len(pose) < 6:
        raise RuntimeError(f"get_position 失败: code={code}, pose={pose}")
    return [float(p) for p in pose[:6]]


def _append_sample(
    state: Dict[str, Any],
    tcp_pose: List[float],
    tcp_is_radian: bool,
    R_tc: np.ndarray,
    t_tc_m: np.ndarray,
    rms_px: float,
    image_bgr: Optional[np.ndarray],
    save_images_dir: Optional[Path],
    sample_index: int,
) -> None:
    entry: Dict[str, Any] = {
        "index": sample_index,
        "tcp_pose_mm_deg": tcp_pose,
        "tcp_pose_is_radian": tcp_is_radian,
        "R_target2cam": np.asarray(R_tc, dtype=np.float64).tolist(),
        "t_target2cam_m": np.asarray(t_tc_m, dtype=np.float64).reshape(3).tolist(),
        "charuco_reprojection_rms_px": rms_px,
    }
    if save_images_dir is not None and image_bgr is not None:
        img_path = save_images_dir / f"sample_{sample_index:03d}.png"
        cv2.imwrite(str(img_path), image_bgr)
        entry["image_path"] = str(img_path.name)
    state["samples"].append(entry)


def main() -> None:
    ap = argparse.ArgumentParser(description="眼到手外标定样本采集（RealSense + xArm + Charuco）")
    ap.add_argument("--arm-ip", type=str, required=True, help="xArm 控制器 IP")
    ap.add_argument("--board", type=Path, default=Path("board_config.yaml"), help="Charuco 板 YAML")
    ap.add_argument("--output", type=Path, default=Path("samples.json"), help="输出样本 JSON")
    ap.add_argument("--tcp-is-radian", action="store_true", help="TCP 角以弧度返回（否则为度）")
    ap.add_argument("--serial", type=str, default=None, help="RealSense 序列号（默认自动选）")
    ap.add_argument("--save-images", type=Path, default=None, help="可选：保存每次样本截图目录")
    args = ap.parse_args()

    board, spec = load_board_yaml(args.board)
    cam = RealSenseEye2Hand(serial=args.serial)
    cam.start()
    K, dist = cam.get_K_dist()

    arm = XArmAPI(args.arm_ip)
    arm.motion_enable(True)
    arm.set_mode(0)
    arm.set_state(0)

    state: Dict[str, Any] = {
        "schemaVersion": SAMPLES_SCHEMA,
        "generatedAt": datetime.now(timezone.utc).isoformat(),
        "camera_serial": cam.serial,
        "board": {
            "dictionary": spec.dictionary_name,
            "squares_x": spec.squares_x,
            "squares_y": spec.squares_y,
            "square_length_m": spec.square_length_m,
            "marker_length_m": spec.marker_length_m,
        },
        "samples": [],
    }

    save_dir = args.save_images
    if save_dir is not None:
        save_dir.mkdir(parents=True, exist_ok=True)

    win = "eye2hand_capture"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)

    print("窗口按键：s=保存样本，q=退出；需 Charuco 稳定检测成功。")
    print("建议 ≥15 组不同姿态。")

    sample_idx = 0
    try:
        while True:
            color, _depth = cam.read_color_aligned_depth()
            ok, rvec, tvec, rms = estimate_board_pose(color, board, K, dist)
            vis = color.copy()
            if ok and rvec is not None and tvec is not None:
                cv2.drawFrameAxes(vis, K, dist, rvec, tvec, spec.square_length_m * 0.8)
                msg = f"OK rms={rms:.2f}px"
                cv2.putText(
                    vis,
                    msg,
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1.0,
                    (0, 255, 0),
                    2,
                )
            else:
                cv2.putText(
                    vis,
                    "No Charuco",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    1.0,
                    (0, 0, 255),
                    2,
                )

            cv2.imshow(win, vis)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("s"):
                if not ok:
                    print("当前帧未检测到 Charuco，跳过。")
                    continue
                tcp = _read_tcp(arm, args.tcp_is_radian)
                R_tc, t_tc = rvec_tvec_to_Rt(rvec, tvec)
                _append_sample(
                    state,
                    tcp,
                    args.tcp_is_radian,
                    R_tc,
                    t_tc,
                    rms,
                    color,
                    save_dir,
                    sample_idx,
                )
                sample_idx += 1
                print(f"已保存样本 {sample_idx}，tcp={tcp[:3]}...")
    finally:
        cv2.destroyWindow(win)
        cam.stop()
        arm.disconnect()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with open(args.output, "w", encoding="utf-8") as f:
        json.dump(state, f, ensure_ascii=False, indent=2)
    print(f"已写入 {args.output}，共 {len(state['samples'])} 组样本。")


if __name__ == "__main__":
    main()
