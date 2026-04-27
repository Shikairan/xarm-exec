# callfunc 各模块说明

与 `callfunc` 下各 **`.py` 源文件** 一一对应（`xxx.py` → `xxx.py.md`）：

| 源文件 | 说明 |
|--------|------|
| [camera.py.md](camera.py.md) | RealSense 内参、对齐深度 |
| [exec_xarm.py.md](exec_xarm.py.md) | 眼在手验证命令行 |
| [tcp_pose_runner.py.md](tcp_pose_runner.py.md) | TCP 指令顺序执行 |
| [vision_geometry.py.md](vision_geometry.py.md) | 像素/深度 → 基座系几何 |
| [xarm_func.py.md](xarm_func.py.md) | 机械臂 TCP 封装与 `pixel_to_base_live` |
| [README_Movement.md](README_Movement.md) | `Movement.py`：`ArmMotion` 与少参运动入口 |

总览与交叉引用见上级 [../README.md](../README.md)。
