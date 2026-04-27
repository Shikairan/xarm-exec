# vision_geometry.py

眼在手上 **简化几何**：像素 + 深度 + RGB 内参 → 相机系点；再经 TCP 位姿与相机相对 TCP 的外参（默认可恒等旋转 + 平移）→ **基座系**坐标。

## 依赖

- `numpy`

## 约定

- **RPY**：`R = Rz(yaw) @ Ry(pitch) @ Rx(roll)`，与 UFACTORY 常用固定轴约定一致；角度与 `get_tcp_pose(..., is_radian=...)` 一致。
- **深度**：推荐 RealSense depth aligned to color，再用 RGB 内参反投影。
- **单位**：TCP 位置 mm；`pixel_to_base` 输出 `P_cam_mm`、`P_base_mm`；`depth_unit` 为 `"m"` 或 `"mm"`。

## 主要接口

| 函数 | 说明 |
|------|------|
| `pixel_depth_to_camera(...)` | 针孔反投影 |
| `pose_vector_to_T_base_tcp(pose, is_radian)` | `[x,y,z,r,p,y]` → 4×4 `T_base_tcp` |
| `compose_point_base(P_cam, T_base_tcp, t_cam_origin_in_tcp, R_cam_in_tcp)` | 相机点 → 基座点 |
| `intrinsics_dict_to_pinhole(rgb_intr)` | 从 `get_realsense_intrinsics` 的 `rgb` dict 取 fx,fy,cx,cy |
| `pixel_to_base(...)` | 一站式：返回 `(code, {"P_cam_mm", "P_base_mm"} 或 error)` |

模块内 `python vision_geometry.py` 含简单自检。

## 相关文档

[camera.py.md](camera.py.md)、[xarm_func.py.md](xarm_func.py.md)、[../README.md](../README.md)
