# 眼到手外（Eye-to-Hand）标定：固定 RealSense + xArm

本目录为**独立**工具链，不依赖仓库内 `callfunc` / `server`。用于：相机固定于环境中，**Charuco 标定板刚性连接在末端**，采集多组「机器人位姿 + 彩色图」后求解相机相对机械臂基座的 6DOF 外参。

## 坐标约定（务必统一）

- **基座系 `base`**：xArm 笛卡尔基坐标系（与 `get_position` 一致）。
- **末端系 `gripper`**：与 TCP 重合（SDK 报告位姿处）。
- **标定板系 `target`**：OpenCV `CharucoBoard` 定义（原点在板角点网格约定处）。
- **相机系 `cam`**：RealSense 彩色相机光学系（与 `align depth to color` 后的 `(u,v)` 一致）。

### OpenCV `calibrateHandEye`（眼到手外）

输入（每组样本）：

- `R_gripper2base`, `t_gripper2base`：将 **gripper 坐标系中一点** 变到 **base**（即 \(P_\mathrm{base} = R\,P_\mathrm{gripper} + t\)）。由 TCP `[x,y,z,roll,pitch,yaw]` 与 UFACTORY 固定轴 RPY 约定 `R = Rz(yaw) Ry(pitch) Rx(roll)` 得到（见 `robot_pose.py`）。
- `R_target2cam`, `t_target2cam`：将 **target（板）坐标系中一点** 变到 **cam**（`estimatePoseCharucoBoard` / Charuco 位姿）。

输出（保存在结果文件中）：

- **`R_cam2base`, `t_cam2base`**：将 **cam 坐标系中一点** 变到 **base**（\(P_\mathrm{base} = R_\mathrm{cam2base}\,P_\mathrm{cam} + t_\mathrm{cam2base}\)）。  
- **平移单位**：结果 JSON 中 **`t_cam2base_mm`** 为毫米；内部调用 OpenCV 时在机器人侧将毫米换算为米、板姿态保持米，与 Charuco 几何一致。

说明：部分 OpenCV Python 绑定的 `help(cv2.calibrateHandEye)` 仍将输出参数写成 `cam2gripper`，与 C++ 参考文档中的 **眼到手外** 输出（相机相对基座）在命名上易混淆；本目录结果文件一律采用 **`R_cam2base` / `t_cam2base`**，与 [`solve_handeye.py`](solve_handeye.py) 一致。

逆变换若需要：`T_base_cam = inv(T_base_from_cam)` 其中 `T_base_from_cam = [R_cam2base|t]` 的齐次形式。

## 依赖

```bash
cd rsserver/eye2hand
pip install -r requirements.txt
```

需：USB RealSense、网络可达的 xArm、打印好的 Charuco 板（参数写入 `board_config.yaml`）。

## 使用步骤

1. 编辑 [`board_config.yaml`](board_config.yaml)（字典类型、方格数、方格边长/标记边长，单位 **米**）。
2. 将标定板刚性固定在末端；相机固定并完整覆盖工作空间。
3. 采集（默认保存 `samples.json`）：

   ```bash
   python capture_cli.py --arm-ip 192.168.1.xxx --board board_config.yaml --output samples.json
   ```

   终端提示下移动机械臂至不同姿态（建议 **≥15** 组，角度与距离多样化），在 Charuco 稳定检测成功时按 **`s`** 保存样本，**`q`** 退出。

4. 求解并写出标定结果（同目录 `calibration_result.json` + `calibration_result.npz`）：

   ```bash
   python solve_handeye.py --samples samples.json --method TSAI
   ```

5. 结果文件可用于将相机系点云/像素反投影点变换到基座系（注意单位与 `R_cam2base` 右手系）。

## 安全

- 首次使用前确认工作空间内无障碍物；建议在限速、低高度下试跑。
- 本工具**不包含**自动规划轨迹；位姿由人工示教或外部程序预先到位后再采集。

## RGB-D 说明

深度用于采集时可辅助目视对齐；**主求解**使用彩色内参 + Charuco 几何（米）。若需用深度对角点做一致性检查，可在自行脚本中用对齐深度与 `(u,v)` 比对。

## `samples.json` 顶层字段（`eye2hand-samples/v1`）

| 字段 | 含义 |
|------|------|
| `camera_serial` | RealSense 序列号 |
| `board` | 板参数摘要（与 `board_config.yaml` 一致） |
| `samples[]` | 各样本 |
| `samples[].tcp_pose_mm_deg` | `[x,y,z,roll,pitch,yaw]`：位置 mm；角度为度 **或** 弧度（见 `tcp_pose_is_radian`） |
| `samples[].R_target2cam` | 3×3，标定板→相机 |
| `samples[].t_target2cam_m` | 长度 3，**米** |
| `samples[].charuco_reprojection_rms_px` | Charuco 重投影 RMS（像素） |
