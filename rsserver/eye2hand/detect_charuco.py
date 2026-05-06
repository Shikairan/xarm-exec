"""
Charuco 检测与 board->camera 位姿（R_target2cam, t_target2cam）。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional, Tuple

import cv2
import numpy as np
import yaml


@dataclass
class BoardSpec:
    dictionary_name: str
    squares_x: int
    squares_y: int
    square_length_m: float
    marker_length_m: float


def load_board_yaml(path: str | Path) -> Tuple[Any, BoardSpec]:
    """加载 YAML，构造 cv.aruco.CharucoBoard + BoardSpec。"""
    path = Path(path)
    with open(path, "r", encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    dict_name = str(raw["dictionary"])
    if not hasattr(cv2.aruco, dict_name):
        raise ValueError(f"未知 ArUco 字典: {dict_name}")
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    sx, sy = int(raw["squares_x"]), int(raw["squares_y"])
    sq = float(raw["square_length"])
    mk = float(raw["marker_length"])
    # OpenCV 4.x: CharucoBoard(squaresX, squaresY, squareLength, markerLength, dictionary)
    board = cv2.aruco.CharucoBoard((sx, sy), sq, mk, aruco_dict)
    spec = BoardSpec(
        dictionary_name=dict_name,
        squares_x=sx,
        squares_y=sy,
        square_length_m=sq,
        marker_length_m=mk,
    )
    return board, spec


def _detect_charuco_points(
    gray: np.ndarray,
    board: Any,
    aruco_dict: Any,
) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
    """返回 charucoCorners, charucoIds 或 (None, None)。"""
    if hasattr(cv2.aruco, "CharucoDetector"):
        det = cv2.aruco.CharucoDetector(board)
        charuco_corners, charuco_ids, _, _ = det.detectBoard(gray)
        return charuco_corners, charuco_ids

    params = cv2.aruco.DetectorParameters()
    corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=params)
    if ids is None or len(ids) == 0:
        return None, None
    retval, charuco_corners, charuco_ids = cv2.aruco.interpolateCornersCharuco(
        corners, ids, gray, board
    )
    if not retval or charuco_corners is None or len(charuco_corners) < 4:
        return None, None
    return charuco_corners, charuco_ids


def estimate_board_pose(
    image_bgr: np.ndarray,
    board: Any,
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
) -> Tuple[bool, Optional[np.ndarray], Optional[np.ndarray], float]:
    """
    :return: ok, rvec (3,1), tvec (3,1), reprojection_rms_px（失败时为 inf）。
    """
    gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    # CharucoBoard 内部字典
    aruco_dict = board.getDictionary()
    charuco_corners, charuco_ids = _detect_charuco_points(gray, board, aruco_dict)
    if charuco_corners is None or charuco_ids is None or len(charuco_corners) < 4:
        return False, None, None, float("inf")

    retval, rvec, tvec = cv2.aruco.estimatePoseCharucoBoard(
        charuco_corners,
        charuco_ids,
        board,
        camera_matrix,
        dist_coeffs,
        None,
        None,
    )
    if not retval:
        return False, None, None, float("inf")

    rvec = np.asarray(rvec, dtype=np.float64).reshape(3, 1)
    tvec = np.asarray(tvec, dtype=np.float64).reshape(3, 1)

    # 重投影 RMS（像素）
    obj_pts, img_pts = board.matchImagePoints(charuco_corners, charuco_ids)
    proj, _ = cv2.projectPoints(obj_pts, rvec, tvec, camera_matrix, dist_coeffs)
    proj = proj.reshape(-1, 2)
    img_pts = img_pts.reshape(-1, 2)
    err = np.linalg.norm(proj - img_pts, axis=1)
    rms = float(np.sqrt(np.mean(err**2)))

    return True, rvec, tvec, rms


def rvec_tvec_to_Rt(rvec: np.ndarray, tvec: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    t = np.asarray(tvec, dtype=np.float64).reshape(3)
    return R, t
