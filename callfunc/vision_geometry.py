"""
像素 + 深度 + 内参 → 相机系 3D 点，再经 TCP 位姿与手眼近似外参变换到机械臂基座系。

简化验证假设（详细误差请用手眼标定缩小）：
- **深度**：推荐 RealSense ``align depth to color``，使 (u,v) 处深度与 RGB 像素一致，再用 **RGB 内参** 反投影；否则须按未对齐几何单独建模。
- **手眼**：``t_cam_origin_in_tcp_mm`` 为相机光心在 TCP 系下的位置；``R_cam_in_tcp`` 默认 ``I`` 表示相机轴与 TCP 轴近似平行，仅用于粗验证。
- **RPY**：与 UFACTORY 常用固定轴约定一致：``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``（roll/pitch/yaw 须与 ``get_tcp_pose(..., is_radian=...)`` 单位一致）。

参考：docs.ufactory.cc；若 ``P_base`` 与实测偏差大，优先检查深度对齐、单位(mm/m)、再做人眼标定替换 ``R_cam_in_tcp`` / 平移。
"""

from __future__ import annotations

import math
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

Array = np.ndarray


def pixel_depth_to_camera(
    u: float,
    v: float,
    depth: float,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    *,
    depth_unit: str = "mm",
) -> Array:
    """
    针孔模型反投影（OpenCV / RealSense 像素约定：u 列向右，v 行向下，Z 沿光轴向前）。

    :param depth: 与 depth_unit 一致；常用 ``mm``（对齐深度可直接用毫米）或 ``m``。
    :return: shape (3,) 的 numpy 向量，单位与 depth 一致。
    """
    if depth_unit == "m":
        z = depth
    elif depth_unit == "mm":
        z = depth
    else:
        raise ValueError("depth_unit must be 'm' or 'mm'")

    x = (float(u) - cx) * z / fx
    y = (float(v) - cy) * z / fy
    return np.array([x, y, z], dtype=np.float64)


def rpy_to_R_base_tcp(roll: float, pitch: float, yaw: float) -> Array:
    """
    TCP 姿态（相对基座）：固定轴 XYZ，与 UFACTORY 文档常用写法一致。

        R = Rz(yaw) @ Ry(pitch) @ Rx(roll)

    roll/pitch/yaw 必须与 ``get_tcp_pose(..., is_radian=...)`` 的单位一致。
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)

    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return Rz @ Ry @ Rx


def R_base_tcp_to_rpy(R: Array) -> Tuple[float, float, float]:
    """
    由旋转矩阵反解 roll, pitch, yaw（**弧度**），与 ``rpy_to_R_base_tcp`` 互逆：

        R = Rz(yaw) @ Ry(pitch) @ Rx(roll)

    在 pitch 接近 ±90°（万向锁）时 yaw/roll 存在不唯一性，数值上采用常见分支。
    """
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    r00, r01, r02 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2])
    r10, r11, r12 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2])
    r20, r21, r22 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2])

    cp = math.hypot(r00, r10)
    pitch = math.atan2(-r20, cp)
    if cp > 1e-8:
        yaw = math.atan2(r10, r00)
        roll = math.atan2(r21, r22)
    else:
        # cos(pitch)≈0 → pitch≈±π/2
        yaw = 0.0
        roll = math.atan2(-r01, r02)
    return roll, pitch, yaw


def camera_origin_in_base_mm(
    tcp_pose: Sequence[float],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    tcp_pose_is_radian: bool,
) -> np.ndarray:
    """
    相机光心在基座系下的位置（mm）。

    与 ``compose_point_base(P_cam=0)`` 一致：``O_base = R_bt @ t_cam + p_tcp``（相机系旋转不改变光心位置）。
    """
    T = pose_vector_to_T_base_tcp(tcp_pose, is_radian=tcp_pose_is_radian)
    R_bt = T[:3, :3]
    p_tcp = T[:3, 3]
    t_ct = np.asarray(t_cam_origin_in_tcp_mm, dtype=np.float64).reshape(3)
    return R_bt @ t_ct + p_tcp


def _orthonormal_basis_z_forward(
    d: Array,
    *,
    world_up: Optional[Array] = None,
) -> Tuple[Array, Array, Array]:
    """构造右手系：第三列为 ``d``（单位），第一、二列为与 ``d`` 正交的单位向量。"""
    z = np.asarray(d, dtype=np.float64).reshape(3)
    nz = float(np.linalg.norm(z))
    if nz < 1e-12:
        raise ValueError("direction vector is zero")
    z = z / nz
    if world_up is None:
        up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    else:
        up = np.asarray(world_up, dtype=np.float64).reshape(3)
    x = np.cross(up, z)
    nx = float(np.linalg.norm(x))
    if nx < 1e-8:
        up = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x = np.cross(up, z)
        nx = float(np.linalg.norm(x))
    if nx < 1e-8:
        raise ValueError("cannot build basis: direction parallel to reference up")
    x = x / nx
    y = np.cross(z, x)
    return x, y, z


def tcp_pose_align_camera_z_to_target_in_base_mm(
    tcp_pose: Sequence[float],
    P_target_base_mm: Sequence[float],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    tcp_pose_is_radian: bool,
    R_cam_in_tcp: Optional[Array] = None,
    world_up: Optional[Array] = None,
) -> Tuple[int, Dict[str, Union[List[float], str]]]:
    """
    保持 TCP 位置不变，仅调整姿态，使相机系 **+Z**（光轴）在基座系下指向 ``P_target_base_mm``。

    使用运动前光心 ``O_cam`` 与目标点构造视线方向；**单步近似**，``t_cam`` 较大时运动后光心会偏移，可再次采集迭代。

    :return: (0, {\"tcp_pose\": [x,y,z,r,p,y], ...}) 或 (非0, {\"error\": ...})。
    """
    try:
        P_t = np.asarray(P_target_base_mm, dtype=np.float64).reshape(3)
        O = camera_origin_in_base_mm(
            tcp_pose,
            t_cam_origin_in_tcp_mm,
            tcp_pose_is_radian=tcp_pose_is_radian,
        )
        delta = P_t - O
        dist = float(np.linalg.norm(delta))
        if dist < 1e-6:
            return -1, {"error": "目标点与相机光心重合，无法定义视线方向"}
        d = delta / dist

        x_ax, y_ax, z_ax = _orthonormal_basis_z_forward(d, world_up=world_up)
        R_desired = np.stack([x_ax, y_ax, z_ax], axis=1)

        if R_cam_in_tcp is None:
            R_ct = np.eye(3, dtype=np.float64)
        else:
            R_ct = np.asarray(R_cam_in_tcp, dtype=np.float64).reshape(3, 3)

        R_bt_new = R_desired @ R_ct.T

        roll, pitch, yaw = R_base_tcp_to_rpy(R_bt_new)

        x, y, z = float(tcp_pose[0]), float(tcp_pose[1]), float(tcp_pose[2])
        out_pose = [x, y, z, roll, pitch, yaw]
        if not tcp_pose_is_radian:
            out_pose = [
                x,
                y,
                z,
                math.degrees(roll),
                math.degrees(pitch),
                math.degrees(yaw),
            ]

        return 0, {
            "tcp_pose": out_pose,
            "tcp_pose_is_radian": tcp_pose_is_radian,
            "camera_origin_base_mm": O.tolist(),
            "direction_unit_base": d.tolist(),
        }
    except Exception as e:
        return -1, {"error": str(e)}


def pose_vector_to_T_base_tcp(
    pose: Sequence[float],
    is_radian: bool,
) -> Array:
    """
    :param pose: [x, y, z, roll, pitch, yaw]，位置 mm；角度由 is_radian 指定弧度或度。
    :return: 4x4 齐次矩阵，将 **TCP 坐标系中的点** 变到 **基座坐标系**。
    """
    x, y, z = float(pose[0]), float(pose[1]), float(pose[2])
    r, p, y_ = float(pose[3]), float(pose[4]), float(pose[5])
    if not is_radian:
        r, p, y_ = math.radians(r), math.radians(p), math.radians(y_)
    R = rpy_to_R_base_tcp(r, p, y_)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T


def camera_optical_axis_unit_in_base(
    tcp_pose: Sequence[float],
    *,
    tcp_pose_is_radian: bool,
    R_cam_in_tcp: Optional[Array] = None,
) -> Array:
    """
    相机系 **+Z**（与 ``pixel_depth_to_camera`` 中光轴/拍摄中心射线一致）在 **基座系**下的单位方向。

    方向为 ``R_bt @ R_cam_in_tcp @ [0,0,1]`` 的单位向量；沿该方向平移 TCP 位置可使相机沿视线前进/后退（姿态不变时）。
    """
    T = pose_vector_to_T_base_tcp(tcp_pose, is_radian=tcp_pose_is_radian)
    R_bt = T[:3, :3]
    if R_cam_in_tcp is None:
        R_ct = np.eye(3, dtype=np.float64)
    else:
        R_ct = np.asarray(R_cam_in_tcp, dtype=np.float64).reshape(3, 3)
    forward_cam = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    v = R_bt @ R_ct @ forward_cam
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        raise ValueError("相机光轴方向退化，请检查位姿与 R_cam_in_tcp")
    return v / n


def tcp_pose_translate_to_center_pixel_in_base_mm(
    tcp_pose: Sequence[float],
    P_cam_mm: Sequence[float],
    P_base_mm: Sequence[float],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    tcp_pose_is_radian: bool,
    R_cam_in_tcp: Optional[Array] = None,
) -> Tuple[int, Dict[str, Union[List[float], str]]]:
    """
    **姿态不变**（RPY 与 ``tcp_pose`` 相同），仅平移 TCP，使 ``P_cam_mm`` 对应物点在相机系下落在光轴上（投影到主点）。

    使用 ``O_cam_new = P_base - Z * z_hat``，其中 ``Z = P_cam_mm[2]``（相机系深度，mm），
    ``z_hat`` 为光轴在基座系单位向量；``p_tcp_new = O_cam_new - R_bt @ t_cam``。

    与 ``tcp_pose_align_camera_z_to_target_in_base_mm``（**位置不变、改姿态**）正交互补。
    """
    try:
        P_cam = np.asarray(P_cam_mm, dtype=np.float64).reshape(3)
        Z = float(P_cam[2])
        if Z <= 1e-9:
            return -1, {"error": "P_cam[2]（深度）须为正"}

        z_hat = camera_optical_axis_unit_in_base(
            tcp_pose,
            tcp_pose_is_radian=tcp_pose_is_radian,
            R_cam_in_tcp=R_cam_in_tcp,
        )
        P = np.asarray(P_base_mm, dtype=np.float64).reshape(3)
        O_new = P - Z * z_hat

        T_bt = pose_vector_to_T_base_tcp(tcp_pose, is_radian=tcp_pose_is_radian)
        R_bt = T_bt[:3, :3]
        t_ct = np.asarray(t_cam_origin_in_tcp_mm, dtype=np.float64).reshape(3)
        p_tcp_new = O_new - R_bt @ t_ct

        roll, pitch, yaw = float(tcp_pose[3]), float(tcp_pose[4]), float(tcp_pose[5])
        new_pose = [
            float(p_tcp_new[0]),
            float(p_tcp_new[1]),
            float(p_tcp_new[2]),
            roll,
            pitch,
            yaw,
        ]
        return 0, {
            "tcp_pose": new_pose,
            "O_cam_new_mm": O_new.tolist(),
            "tcp_pose_is_radian": tcp_pose_is_radian,
        }
    except Exception as e:
        return -1, {"error": str(e)}


def compose_point_base(
    P_cam: Array,
    T_base_tcp: Array,
    t_cam_origin_in_tcp: Array,
    R_cam_in_tcp: Optional[Array] = None,
) -> Array:
    """
    将相机坐标系下的点变到基座系。

    - ``t_cam_origin_in_tcp``：相机光心在 **TCP 坐标系**下的位置（mm）。
    - ``R_cam_in_tcp``：从相机系到 TCP 系的旋转（3x3）；验证阶段默认可用单位阵（两系轴向对齐）。

    关系：P_tcp = R_cam_in_tcp @ P_cam + t_cam_origin_in_tcp；
         P_base = R_base_tcp @ P_tcp + t_tcp_in_base（由 T_base_tcp 给出）。
    """
    if R_cam_in_tcp is None:
        R_cam_in_tcp = np.eye(3, dtype=np.float64)
    P_cam = np.asarray(P_cam, dtype=np.float64).reshape(3)
    t_ct = np.asarray(t_cam_origin_in_tcp, dtype=np.float64).reshape(3)

    P_tcp = R_cam_in_tcp @ P_cam + t_ct
    R_bt = T_base_tcp[:3, :3]
    t_bt = T_base_tcp[:3, 3]
    return R_bt @ P_tcp + t_bt


def intrinsics_dict_to_pinhole(rgb_intr: Dict[str, Any]) -> Tuple[float, float, float, float]:
    """从 ``get_realsense_intrinsics`` 返回的 ``rgb`` 字典读取 fx, fy, cx, cy。"""
    return (
        float(rgb_intr["fx"]),
        float(rgb_intr["fy"]),
        float(rgb_intr["ppx"]),
        float(rgb_intr["ppy"]),
    )


def pixel_to_base(
    u: float,
    v: float,
    depth: float,
    rgb_intrinsics: Dict[str, Any],
    tcp_pose: Sequence[float],
    t_cam_origin_in_tcp_mm: Sequence[float],
    *,
    tcp_pose_is_radian: bool = False,
    depth_unit: str = "mm",
    R_cam_in_tcp: Optional[Array] = None,
) -> Tuple[int, Dict[str, Union[List[float], str]]]:
    """
    单点：像素 (u,v) + 深度 + RGB 内参 + 当前 TCP 位姿 + 手眼平移（验证用）→ 基座系下的 XYZ（mm）。

    :param depth_unit: ``mm`` 或与 RealSense ``get_distance`` 一致的 ``m``。
    :param t_cam_origin_in_tcp_mm: 相机光心在 TCP 系下的坐标（mm）；旋转近似为单位阵时需实测/估计。
    :return: (0, {\"P_cam_mm\": [...], \"P_base_mm\": [...]}) 或 (非0, {\"error\": ...})。
    """
    try:
        fx, fy, cx, cy = intrinsics_dict_to_pinhole(rgb_intrinsics)
        P_cam = pixel_depth_to_camera(u, v, depth, fx, fy, cx, cy, depth_unit=depth_unit)
        if depth_unit == "m":
            P_cam_mm = P_cam * 1000.0
        else:
            P_cam_mm = P_cam.copy()

        T_bt = pose_vector_to_T_base_tcp(tcp_pose, is_radian=tcp_pose_is_radian)
        P_base = compose_point_base(
            P_cam_mm,
            T_bt,
            np.asarray(t_cam_origin_in_tcp_mm, dtype=np.float64),
            R_cam_in_tcp=R_cam_in_tcp,
        )
        return 0, {
            "P_cam_mm": P_cam_mm.tolist(),
            "P_base_mm": P_base.tolist(),
        }
    except Exception as e:
        return -1, {"error": str(e)}


def _self_check() -> None:
    """简单数值自检：零姿态、相机与 TCP 重合时，点应等于基座位置 + 相机点。"""
    pose = [100.0, 200.0, 300.0, 0.0, 0.0, 0.0]
    T = pose_vector_to_T_base_tcp(pose, is_radian=False)
    P_cam = np.array([10.0, 20.0, 50.0])
    t_zero = np.zeros(3)
    out = compose_point_base(P_cam, T, t_zero, R_cam_in_tcp=None)
    assert np.allclose(out, np.array([110.0, 220.0, 350.0]))
    print("vision_geometry self-check ok:", out)

    rng = np.random.default_rng(0)
    for _ in range(20):
        r, p, y = (float(rng.uniform(-1.0, 1.0)) for _ in range(3))
        R = rpy_to_R_base_tcp(r, p, y)
        r2, p2, y2 = R_base_tcp_to_rpy(R)
        R2 = rpy_to_R_base_tcp(r2, p2, y2)
        assert np.linalg.norm(R - R2) < 1e-10
    print("R_base_tcp_to_rpy round-trip ok")

    code, d = tcp_pose_align_camera_z_to_target_in_base_mm(
        [0.0, 0.0, 300.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 400.0],
        [0.0, 0.0, 0.0],
        tcp_pose_is_radian=False,
    )
    assert code == 0
    R_bt = rpy_to_R_base_tcp(
        *[math.radians(x) for x in d["tcp_pose"][3:]],
    )
    dvec = R_bt @ np.array([0.0, 0.0, 1.0])
    assert abs(float(np.dot(dvec, np.array([0.0, 0.0, 1.0]))) - 1.0) < 1e-9
    print("tcp_pose_align_camera_z_to_target_in_base_mm sanity ok")

    ax = camera_optical_axis_unit_in_base(
        [0.0, 0.0, 300.0, 0.0, 0.0, 0.0],
        tcp_pose_is_radian=False,
    )
    assert abs(float(np.linalg.norm(ax)) - 1.0) < 1e-12
    print("camera_optical_axis_unit_in_base norm ok")

    ct, tr = tcp_pose_translate_to_center_pixel_in_base_mm(
        [100.0, 200.0, 300.0, 0.0, 0.0, 0.0],
        [10.0, 0.0, 100.0],
        [110.0, 200.0, 400.0],
        [0.0, 0.0, 0.0],
        tcp_pose_is_radian=False,
    )
    assert ct == 0
    assert np.allclose(tr["tcp_pose"][:3], [110.0, 200.0, 300.0])
    zh = camera_optical_axis_unit_in_base(
        [100.0, 200.0, 300.0, 0.0, 0.0, 0.0],
        tcp_pose_is_radian=False,
    )
    Pv = np.array([110.0, 200.0, 400.0])
    On = np.array(tr["O_cam_new_mm"])
    w = Pv - On
    assert abs(float(np.linalg.norm(np.cross(w, zh)))) < 1e-9
    print("tcp_pose_translate_to_center_pixel_in_base_mm sanity ok")


if __name__ == "__main__":
    _self_check()
