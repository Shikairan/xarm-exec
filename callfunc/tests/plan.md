# callfunc 真机 / 联调测试清单

在仓库根目录（包含 `callfunc`、`xArm-Python-SDK`）下执行下列步骤。**测试前确认急停可达、工作空间无障碍、速度与位姿在安全范围内**。

下文用 `YOUR_ARM_IP` 表示机械臂实际 IP（请替换，例如 `192.168.1.xxx`）。

---

## 1. 环境自检（不接机械臂、不接相机）

验证 Python 几何逻辑无异常。

```bash
# 眼在手上几何自检；应打印 vision_geometry self-check ok
python callfunc/vision_geometry.py
```

---

## 2. 离线链路（不接机械臂、不接相机）

验证 `exec_xarm` 数学链路；无硬件依赖。

```bash
# mock TCP 位姿 + 占位内参 + 手动深度；确认能打印 P_cam_mm / P_base_mm
python -m callfunc.exec_xarm --mock-arm --offline --depth-m 0.5 --json
```

---

## 3. RealSense 单机（不接机械臂）

验证相机驱动、默认分辨率与内参读取。（需插入 RealSense，已安装 `pyrealsense2`。）

```bash
# 读取当前设备默认档下的 RGB/Depth 内参；终端会打印 color 分辨率与 fps
python -m callfunc.camera
```

```bash
# 同上，JSON 输出便于保存对照
python -m callfunc.camera --json
```

---

## 4. 机械臂单机（不接相机）

验证网络、`xarm`、当前 TCP 读数；**首次建议在低速、安全姿态附近操作**。

以下命令会连接机械臂并 **读取一次 TCP**，若使用 `--depth-m` 仍会尝试打开 RealSense 读内参——**无相机时请改用第 5 节的 `--offline` 或跳过带深度的命令**。

```bash
# 仅读 TCP + 占位深度 1.0 m + 读相机内参（无相机时会失败；有相机则执行）
python -m callfunc.exec_xarm --ip YOUR_ARM_IP --depth-m 0.8 --json
```

若无 RealSense，用手动深度但跳过相机内参（占位内参）：

```bash
# 读真实 TCP + 占位内参（640×480 占位 fx/fy）+ 手动深度 0.8 m
python -m callfunc.exec_xarm --ip YOUR_ARM_IP --offline --depth-m 0.8 --json
```

---

## 5. 机械臂 + RealSense（眼在手单点验证）

验证对齐深度、`pixel_to_base` 与当前 TCP。**先确认 `t_cam_origin_in_tcp_mm`（tx/ty/tz）与你的安装大致相符**。

```bash
# 单次开流：对齐深度 + 内参；像素 (u,v) 处深度与彩色图对齐；（u,v) 须在图像范围内
python -m callfunc.exec_xarm --ip YOUR_ARM_IP --camera --u 320 --v 240 --tx 0 --ty 0 --tz 50 --json
```

可选锁定相机分辨率（须为设备支持的档位）：

```bash
python -m callfunc.exec_xarm --ip YOUR_ARM_IP --camera --u 320 --v 240 --width 640 --height 480 --tx 0 --ty 0 --tz 50 --json
```

---

## 6. TCP 顺序执行（run_tcp_pose_plan）

在 **已完成使能** 的会话中调用示例计划；以下为命令行快速验证（请先根据工作空间修改 `tcp_pose_runner` 中的 `EXAMPLE_TCP_PLAN` 数值）。

```bash
# 在仓库根目录执行；未 pip install xarm 时可加上本地 SDK 路径
export PYTHONPATH="$(pwd)/xArm-Python-SDK:$(pwd)"
python -c "
from callfunc.tcp_pose_runner import EXAMPLE_TCP_PLAN, run_tcp_pose_plan
from callfunc.xarm_func import XArmAPI
arm = XArmAPI('YOUR_ARM_IP')
arm.motion_enable(enable=True)
arm.set_mode(0)
arm.set_state(0)
rows = run_tcp_pose_plan(arm, EXAMPLE_TCP_PLAN)
print(rows)
arm.disconnect()
"
```

---

## 7. 参考官方关节运动示例（可选）

对照 UFACTORY 自带示例，确认 SDK 与本机接线正常。

```bash
# 路径以你仓库为准；用于对比「仅 SDK」是否正常
python xArm-Python-SDK/example/wrapper/xarm7/2001-move_joint.py YOUR_ARM_IP
```

---

## 检查要点（真机）

| 步骤 | 关注 |
|------|------|
| exec_xarm | `pixel_to_base_code == 0`；`P_base_mm` 数量级是否合理 |
| JSON | `camera_stream.color_width/height` 与 `(u,v)` 是否在画面内 |
| tcp_pose_runner | 每步 `success`；失败看 `code` / `abort_after` |

---

## 备注

- 若未全局安装 `xarm`，可将 `PYTHONPATH` 设为当前目录下的 `xArm-Python-SDK` 根路径；`exec_xarm.py` 会自动尝试插入该路径。
- `EXAMPLE_TCP_PLAN` 内笛卡尔目标为示例值，**真机前务必按现场修改**，避免超限或碰撞。
