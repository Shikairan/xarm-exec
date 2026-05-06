"""
从 samples JSON 读取多组位姿，调用 cv2.calibrateHandEye，写出标定结果。
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_SOLVE_ROOT = Path(__file__).resolve().parent
if str(_SOLVE_ROOT) not in sys.path:
    sys.path.insert(0, str(_SOLVE_ROOT))
from typing import Any, Dict, List, Tuple

import cv2
import numpy as np

from robot_pose import split_gripper2base_for_handeye, tcp_pose_to_T_base_gripper
from save_calibration import save_calibration


METHOD_MAP = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def _load_samples(path: Path) -> Dict[str, Any]:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _sample_arrays(
    data: Dict[str, Any],
) -> Tuple[
    List[np.ndarray],
    List[np.ndarray],
    List[np.ndarray],
    List[np.ndarray],
]:
    """OpenCV 输入：gripper->base 与 target->cam；机器人平移毫米 -> 米。"""
    R_gb: List[np.ndarray] = []
    t_gb: List[np.ndarray] = []
    R_tc: List[np.ndarray] = []
    t_tc: List[np.ndarray] = []

    for s in data["samples"]:
        pose = s["tcp_pose_mm_deg"]
        is_rad = bool(s.get("tcp_pose_is_radian", False))
        T_bg = tcp_pose_to_T_base_gripper(pose, is_radian=is_rad)
        R, t = split_gripper2base_for_handeye(T_bg)
        # OpenCV 命名：gripper2base
        R_gb.append(R)
        t_gb.append(t / 1000.0)  # mm -> m

        R_tc.append(np.asarray(s["R_target2cam"], dtype=np.float64).reshape(3, 3))
        t_m = np.asarray(s["t_target2cam_m"], dtype=np.float64).reshape(3, 1)
        t_tc.append(t_m)

    return R_gb, t_gb, R_tc, t_tc


def run_solve(
    samples_path: Path,
    method: str,
    out_dir: Path,
) -> Dict[str, Any]:
    data = _load_samples(samples_path)
    if data.get("schemaVersion") != "eye2hand-samples/v1":
        raise ValueError(f"未知 samples schemaVersion: {data.get('schemaVersion')}")

    samples = data["samples"]
    if len(samples) < 3:
        raise ValueError(f"样本过少（{len(samples)}），建议至少 10～15 组")

    method_u = method.upper()
    if method_u not in METHOD_MAP:
        raise ValueError(f"未知 method: {method}；可选 {list(METHOD_MAP.keys())}")

    R_gb, t_gb, R_tc, t_tc = _sample_arrays(data)

    R_cam2base, t_cam2base = cv2.calibrateHandEye(
        R_gb,
        t_gb,
        R_tc,
        t_tc,
        method=METHOD_MAP[method_u],
    )

    R_cb = np.asarray(R_cam2base, dtype=np.float64)
    t_cb = np.asarray(t_cam2base, dtype=np.float64).reshape(3)

    extras: Dict[str, Any] = {
        "per_sample_tcp_reproj_note": "Hand-eye 闭式解无单一 RMS；以下为采集时 Charuco 像素 RMS 统计",
        "charuco_rms_px_stats": _charuco_stats(samples),
    }

    board_summary = data.get("board", {})
    cam_serial = str(data.get("camera_serial", ""))

    paths = save_calibration(
        R_cam2base=R_cb,
        t_cam2base_m=t_cb,
        camera_serial=cam_serial,
        board_summary=board_summary,
        method_name=method_u,
        sample_count=len(samples),
        extras=extras,
        out_dir=out_dir,
        stem="calibration_result",
    )

    return {
        "R_cam2base": R_cb,
        "t_cam2base_m": t_cb,
        "output_files": {k: str(v) for k, v in paths.items()},
    }


def _charuco_stats(samples: List[Dict[str, Any]]) -> Dict[str, float]:
    errs = [float(s.get("charuco_reprojection_rms_px", float("nan"))) for s in samples]
    arr = np.asarray(errs, dtype=np.float64)
    arr = arr[np.isfinite(arr)]
    if arr.size == 0:
        return {}
    return {
        "mean": float(np.mean(arr)),
        "max": float(np.max(arr)),
        "min": float(np.min(arr)),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Eye-to-hand 求解（OpenCV calibrateHandEye）")
    ap.add_argument("--samples", type=Path, required=True, help="capture_cli 生成的 samples.json")
    ap.add_argument(
        "--method",
        default="TSAI",
        choices=list(METHOD_MAP.keys()),
        help="Hand-eye 算法（默认 TSAI）",
    )
    ap.add_argument(
        "--out-dir",
        type=Path,
        default=Path("."),
        help="输出 calibration_result.json / .npz 的目录",
    )
    args = ap.parse_args()

    result = run_solve(args.samples, args.method, args.out_dir)
    t_mm = result["t_cam2base_m"] * 1000.0
    print("标定完成。")
    print("t_cam2base (mm):", np.round(t_mm, 3).tolist())
    print("输出:", result["output_files"])


if __name__ == "__main__":
    main()
