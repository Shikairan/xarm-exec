"""
xArm TCP 位姿 -> 齐次变换 T_base_gripper（P_base = R * P_gripper + t）。

RPY 与 UFACTORY 常用约定一致：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。
与仓库 callfunc/vision_geometry.py 中 rpy_to_R_base_tcp 算法一致（此处复制以避免依赖）。
"""

from __future__ import annotations

import math
from typing import Sequence, Tuple

import numpy as np


def rpy_to_R_base_tcp(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """固定轴 RPY -> 3x3 旋转矩阵（roll/pitch/yaw 与 get_position 单位一致）。"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return Rz @ Ry @ Rx


def tcp_pose_to_T_base_gripper(
    pose: Sequence[float],
    *,
    is_radian: bool,
) -> np.ndarray:
    """
    :param pose: [x, y, z, roll, pitch, yaw]；位置 mm。
    :return: 4x4，齐次变换 gripper -> base（左乘列向量 [x,y,z,1]^T）。
    """
    x, y, z = float(pose[0]), float(pose[1]), float(pose[2])
    roll, pitch, yaw = float(pose[3]), float(pose[4]), float(pose[5])
    R = rpy_to_R_base_tcp(roll, pitch, yaw)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.array([x, y, z], dtype=np.float64)
    return T


def T_to_Rt(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """4x4 -> R (3x3), t (3,)。"""
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    R = T[:3, :3].copy()
    t = T[:3, 3].copy()
    return R, t


def split_gripper2base_for_handeye(
    T_base_gripper: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """
    OpenCV calibrateHandEye 所需：将点从 gripper 表达到 base（与 P_base = T @ P_g 一致）。

    T_base_gripper 为 gripper 点在 base 下：P_base = R * P_gripper + t。
    """
    R = T_base_gripper[:3, :3]
    t = T_base_gripper[:3, 3]
    return R, t.reshape(3, 1)
