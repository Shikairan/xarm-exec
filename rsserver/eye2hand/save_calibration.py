"""标定结果写入 JSON（人类可读 + mm）与 NPZ（numpy 加载）。"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Optional

import numpy as np


SCHEMA_VERSION = "eye2hand-calibration/v1"


def save_calibration(
    *,
    R_cam2base: np.ndarray,
    t_cam2base_m: np.ndarray,
    camera_serial: str,
    board_summary: Dict[str, Any],
    method_name: str,
    sample_count: int,
    extras: Optional[Dict[str, Any]] = None,
    out_dir: str | Path,
    stem: str = "calibration_result",
) -> Dict[str, Path]:
    """
    写入 ``{stem}.json`` 与 ``{stem}.npz`` 到 ``out_dir``。

    JSON 中 ``t_cam2base_mm`` 为相机原点在基座系平移（毫米）。
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    R = np.asarray(R_cam2base, dtype=np.float64).reshape(3, 3)
    t_m = np.asarray(t_cam2base_m, dtype=np.float64).reshape(3)
    t_mm = (t_m * 1000.0).tolist()

    payload: Dict[str, Any] = {
        "schemaVersion": SCHEMA_VERSION,
        "generatedAt": datetime.now(timezone.utc).isoformat(),
        "method": method_name,
        "camera_serial": camera_serial,
        "sample_count": sample_count,
        "board": board_summary,
        "convention": {
            "R_cam2base": "P_base = R_cam2base @ P_cam + t_cam2base（t 与 P 同单位；JSON 中 t 额外给出毫米）",
            "t_cam2base_mm": "相机原点在基座坐标系下的位置（毫米）",
        },
        "R_cam2base": R.tolist(),
        "t_cam2base_m": t_m.tolist(),
        "t_cam2base_mm": t_mm,
    }
    if extras:
        payload["extras"] = extras

    json_path = out_dir / f"{stem}.json"
    npz_path = out_dir / f"{stem}.npz"

    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)

    np.savez(
        npz_path,
        R_cam2base=R,
        t_cam2base_m=t_m,
        t_cam2base_mm=np.asarray(t_mm, dtype=np.float64),
        schemaVersion=np.array(SCHEMA_VERSION),
    )

    return {"json": json_path, "npz": npz_path}
