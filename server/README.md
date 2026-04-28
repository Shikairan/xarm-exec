# server 统一入口

在单进程内完成：**RealSense RGB → UDP（MPEG-TS）**、**Kafka 消费运动计划 JSON**、**xArm 按 `run_tcp_pose_plan` 执行**。

## 依赖

- 仓库既有：`pyrealsense2`、`numpy`、系统 `ffmpeg`、`xArm-Python-SDK`（或已安装 `xarm` 包）。
- Kafka 客户端（本入口使用纯 Python 实现，无 librdkafka 二进制）：

```bash
pip install kafka-python
```

若集群较老、握手报错，可在 `server/main.py` 中为 `KafkaConsumer` 增加 `api_version` 等参数（首版未暴露 CLI）。

## 启动

在**仓库根目录**执行（`--kafka-bootstrap`、`--arm-ip` 必填）：

```bash
python server/main.py \
  --kafka-bootstrap localhost:9092 \
  --arm-ip 192.168.1.198
```

常用可选参数：

| 参数 | 说明 | 默认 |
|------|------|------|
| `--udp-url` | RGB UDP 目标（ffmpeg 格式，建议保留末尾 `/`） | `udp://10.213.35.42:18080/` |
| `--kafka-topic` | 订阅 topic | `tcp_pose_plans` |
| `--consumer-group` | 消费者组 | `xarm-server-consumer` |
| `--verbose` | DEBUG 日志 | 关 |

多相机可在运行前设置环境变量 `REALSENSE_SERIAL`（与 `rsserver/realsense_rgb_udp_depth.py` 一致）。

## Kafka 消息 JSON 约定

1. 消息体为 **UTF-8** 文本，且为合法 **JSON object**（根类型必须是 `{}`）。
2. 与 [`callfunc/tcp_pose_runner.py`](../callfunc/tcp_pose_runner.py) 中 `run_tcp_pose_plan` 一致，计划对象须包含非空的 **`steps`**、**`instructions`** 或 **`sequence`**（三选一，值为非空 **list**）。
3. **外层包装**：若根对象含 **`"plan"`** 且为 object，且其中满足上一条，则仅对 **`data["plan"]`** 执行；否则对整个根 object 执行（根对象自身须满足第 2 条）。
4. 可选字段如 **`stop_on_error`**（布尔）等行为与 `run_tcp_pose_plan` 文档一致。

每条合法消息会**同步**执行完当前计划后再拉取下一条（单线程阻塞，避免计划交错）。

### `move_along_optical_axis`（本进程内）

`server/main.py` 在 `RealSenseRgbUdpDepth.start()` 成功后会调用 `callfunc.plan_depth_camera.set_plan_depth_camera(cam)`。在此状态下，计划中 **`action` 为 `move_along_optical_axis`** 时，**`params.distance_mm` 表示目标测距（毫米）**：在默认采样像素（彩色内参主点，无内参则用深度图中心）处通过 **`get_depth_frame`（非阻塞最新深帧，内部对空帧短重试）**读距离，沿相机光轴小步运动，直到读数进入 **`tolerance_mm`**（默认 2）以内或达到 **`max_iterations`**（默认 80）。

可选 **`params`** 键：`u` / `v`（采样像素，整数）、`step_mm`（单步最大位移，默认 5）、`tolerance_mm`、`max_iterations`、`speed`、`wait`、`dry_run`（为 `true` 时只读一帧深度并返回差值，不运动）、`R_cam_in_tcp` 等（与 `Movement` 一致）。

**未**注册 `plan_depth_camera` 时，`move_along_optical_axis` 会**失败**（与「固定位移」无兼容）；开环单步平移请直接使用 `xarm_func.move_tcp_along_camera_optical_axis`。

**`align_view_by_translation` / `align_camera_to_pixel`**：在本进程内已 `set_plan_depth_camera` 时，与上文的 `move_along` 一样复用 `RealSenseRgbUdpDepth` 的**同一条** pipeline；深度在采集侧已用 `rs.align(align to color)` 后缓存，与 `callfunc` 的独立单帧开流不并存。

**说明**：若某像素处深度为 0/无效，对齐或目标测距步骤会失败。

## 安全说明

Kafka 消息会直接驱动机械臂运动。请仅在**可信网络**、**带 ACL 的 topic** 上使用，并限制生产端权限。

## 进程内顺序与退出

1. 启动 `RealSenseRgbUdpDepth` 并 `start()`，随后 `set_plan_depth_camera(cam)`；推流成功后才创建 Kafka 消费者。
2. 连接机械臂：`motion_enable(True)`、`set_mode(0)`、`set_state(0)`。
3. `KafkaConsumer.poll` 循环处理消息。
4. 收到 `SIGINT`/`SIGTERM` 或异常退出时：**`clear_plan_depth_camera()`**，再关闭 Kafka 消费者，再 **`RealSenseRgbUdpDepth.stop()`**，最后 **`arm.disconnect()`**。
