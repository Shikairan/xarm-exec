---
name: shikairan-run-xarm-nl-yolo-point
description: >
  在 shikairan 仓库中，根据用户自然语言目标与 YOLO 一帧数据（推荐 v2：类名 -> 多个中心点 [[x,y],...]；
  或 v1：detections+xyxy；或裸字典仅含 centersByClass）编排 xArm：选点、对准光轴、沿光轴靠近。
  支持复合自然语言（先…再… / 先 A 后 B）：同一帧 centersByClass 中为两类各选一点并编排顺序 steps（找 A→指 A→回初始位→找 B→指 B）；顺序双目标时段间须先 return_to_initial_tcp_pose（见正文）。
  move_along_optical_axis 在「未注册深度源」下为位移 mm，在 server+RealSense 同进程下可为目标测距 mm（见正文）。
  需 RealSense 与已使能机械臂。先中文要点，再唯一 fenced JSON 运动计划块。
---

# xArm：自然语言 + YOLO 对准/靠近（教练式 Skill）

结构对齐仓库内 [`play-game/SKILL.md`](../play-game/SKILL.md)：**目标 / 固定输入 / 推理顺序 / 输出一致性 / 强制两段式输出 / 兜底**；领域换为机械臂 + YOLO。

## 目标

本 Skill 相当于「视觉 + 机械臂」侧的 **编排教练**：

- **不**直接连接硬件、**不**代替运行时代码执行。
- 根据 **用户自然语言目标** + **YOLO 检测结果**（或下方固定输入包），输出：
  1. 给人看的 **中文要点**（安全与理由）。
  2. 给执行器用的 **严格 JSON 运动计划**（与 [`callfunc/tcp_pose_runner.run_tcp_pose_plan`](../callfunc/tcp_pose_runner.py) 兼容的 `steps`，或等价说明）。

执行器负责注入已连接并使能的 `XArmAPI` 并调用 `run_tcp_pose_plan(arm, plan)`。

## 运行上下文

默认仓库已具备：

- [`callfunc/Movement.py`](../callfunc/Movement.py)：`ArmMotion`、`align_view_by_translation`、`move_along_optical_axis`（**位移 / 目标测距** 双语义，见下）、`back_to_start_pose` 等。
- [`callfunc/tcp_pose_runner.py`](../callfunc/tcp_pose_runner.py)：`ACTION_HANDLERS`、`run_tcp_pose_plan`。
- YOLO 侧常见两种形态：
  - **v2（推荐）**：一帧对象 **`centersByClass`**：键为类别名（如 `cup`、`apple`），值为若干 **中心点** `[[x,y], ...]`（像素，与图像分辨率一致，常见 1280×720）。
  - **v1（兼容）**：[`yolo/udp_yolo_receiver.py`](../yolo/udp_yolo_receiver.py) 的 `frames[].detections[]`：`class_name`、`confidence`、`xyxy`，中心需自行算 `((x1+x2)/2, (y1+y2)/2)`。
- 若上游**只**给裸字典（无 `schemaVersion` 外层），形如 `{"cup": [[798.84, 413.09]], "apple": [[687.43, 313.47], ...]}`，则 **等价于** `yolo.centersByClass`；`userTarget` 取对话中的自然语言，由执行器或模型在脑中补全外层字段。

本 Skill 职责：在 **语义不确定、多实例、无置信度、安全距离** 上帮执行器做 **稳定、可审计** 的决策，而不是随意发挥创意轨迹。

## 固定输入包（推荐）

喂给本技能的输入，**推荐**严格遵循下列结构（与 `play-game` 的「固定 Schema + 示例」同一思路），并与仓库内文件一致：

- [yolo-target-window.schema.json](yolo-target-window.schema.json)
- [yolo-target-window.example.json](yolo-target-window.example.json)（v2 主示例）
- [yolo-target-window.example-v1-detections.json](yolo-target-window.example-v1-detections.json)
- [yolo-target-window.example-bare-centers.json](yolo-target-window.example-bare-centers.json)（裸字典）
- [yolo-target-window.example-ambiguous-apples.json](yolo-target-window.example-ambiguous-apples.json)
- [yolo-target-window.example-align-only.json](yolo-target-window.example-align-only.json)
- [yolo-target-window.example-dual-target-sequential.json](yolo-target-window.example-dual-target-sequential.json)（**v2**：顺序双目标「先 A 再 B」，与用例 H / 段间 `return_to_initial_tcp_pose` 配套）

### 顶层必填

| 字段 | 说明 |
|------|------|
| `schemaVersion` | `run-xarm-yolo-target/v2`（**推荐**）或 `v1`（旧版 detections） |
| `generatedAt` | ISO 8601 时间 |
| `userTarget` | 用户自然语言目标 |
| `yolo` | 对象，**二选一**：见下 |

### `yolo` 对象（`v2`：中心点图）

| 字段 | 说明 |
|------|------|
| `centersByClass` | **必填（v2）**。键 = 识别到的物体英文名（与上游一致，如 `cup`）；值 = 该类 **多个实例** 的中心列表，每项为 **`[x, y]`** 两个浮点像素坐标。 |
| `frameIndex` | 可选；多帧流水线时帧下标，**`-1` 表示当前包即单帧**。 |
| `source` | 可选：数据来源描述 |

**示例（即上游一帧）：** `{"cup": [[798.84, 413.09]], "apple": [[687.43, 313.47], [681.87, 130.97]], "chair": [[172.76, 315.93], [1176.2, 581.31]]}`

### `yolo` 对象（`v1`：检测框列表）

| 字段 | 说明 |
|------|------|
| `detections` | **必填（v1）**。每项含 `class_name`、`confidence`、`xyxy`；像素中心由模型计算。 |
| `frameIndex` | 与旧版一致，可与 `frames` 下标对应 |
| `source` | 可选 |

### 可选 `constraints`

| 字段 | 说明 |
|------|------|
| `dryRunFirst` | 默认建议 `true`：先 `dry_run` 对准再实动 |
| `maxApproachMmPerStep` | 仅当 **`move_along_optical_axis` 为位移模式**（未注册深度源，见下文）时：单次沿光轴位移毫米上限建议，默认 **25–30** |
| `imageWidth` / `imageHeight` | 默认 1280 / 720，用于 sanity check 像素中心 |

### 输入包示例（v2，推荐）

```json
{
  "schemaVersion": "run-xarm-yolo-target/v2",
  "generatedAt": "2026-04-21T12:00:00+08:00",
  "userTarget": "指向苹果",
  "yolo": {
    "frameIndex": -1,
    "centersByClass": {
      "cup": [[798.84, 413.09]],
      "apple": [[687.43, 313.47], [681.87, 130.97]],
      "chair": [[172.76, 315.93], [1176.2, 581.31]]
    }
  },
  "constraints": {
    "dryRunFirst": true,
    "maxApproachMmPerStep": 25,
    "imageWidth": 1280,
    "imageHeight": 720
  }
}
```

### 使用原则（与 play-game「固定窗口」同理）

- **不要把**完整 YOLO 历史所有帧无筛选塞进模型；只保留 **当前决策用的一帧** 的 `centersByClass`（或等价裸字典）。
- **v2 无 per-box confidence**：多实例时须在中文中说明 **选点规则**；默认可取 **距图像中心 `(W/2,H/2)` 欧氏距离最小** 的中心；若仍ambiguous，设 `needsUserConfirm: true`。
- **v1** 仍可按 `confidence` 排序。
- 若用户目标模糊，在 `userTarget` 中仍写原话，由模型列出 **候选类名/候选中心** 并倾向 **请求确认**（`needsUserConfirm: true`）。

## 收到输入包后的推理顺序

1. **读 `userTarget`**：提取目标物体类别或描述（中/英/口语）。若表达 **顺序双意图**（例如「先找到/指向 A，再找到/指向 B」「先苹果再杯子」「先看杯子再看苹果」），拆成 **有序** 的两个语义目标（类名或别名），后续分别为其选点并编排 **两段** steps（先完整执行第一段再执行第二段）。
2. **读 YOLO**：
   - **v2**：在 `yolo.centersByClass`（或裸字典顶层）中找与目标语义匹配的 **键**（`cup`/`apple`/…；别名如 杯子→`cup`）。
   - **v1**：在 `yolo.detections` 里按 `class_name` 与 `confidence` 匹配。
3. **多实例（v2 同键多点）**：同一类名下列表长度可能大于 1。若无上游置信度：默认取 **距图像中心最近** 的 `[x,y]`；若两点距离接近或用户目标含糊，设 `needsUserConfirm: true`，**不要**随机选点。**v1** 仍优先高 `confidence`。
4. **像素中心**：**单目标**时 v2 直接使用选中的 `[x, y]` 作为 `target_pixel`；v2 校验 `0<=x<W`、`0<=y<H`（若提供 `constraints.imageWidth/Height`）。v1 用框中心公式。**顺序双目标**时为两个目标各选一个 `[x,y]`（第一个对应 `selected`/`target_pixel`，第二个记入 `targets`），细节见下条。
5. **编排动作**（与 Movement 语义对齐）：
   - 先 **`get_tcp_pose`**（可选但推荐）。
   - **`align_view_by_translation`**：参数 `x`,`y` 为像素中心；若 `dryRunFirst` 为真，**第一步**对齐使用 `dry_run: true`，第二步再实动（或仅一步实动由你判断，须在中文中说明）。
   - **`move_along_optical_axis`**：
     - **位移模式**（常见：`test-tool/run_tcp_pose_plan`、未注册 `plan_depth_camera`）：`distance_mm` 为单次沿光轴位移，**不超过** `maxApproachMmPerStep`；禁止单次超大值；可拆成多步小位移。
     - **目标测距模式**（仅 [`server/main.py`](../server/main.py) 同进程已 `set_plan_depth_camera`）：`distance_mm` 为希望达到的**前方测距毫米**（闭环至 `tolerance_mm`）；此时**不要**再用 `maxApproachMmPerStep` 约束 `distance_mm`，应改用 `params.step_mm` 控制单步；须在中文中写明「深度闭环到目标距离」。
   - 结束可再 **`get_tcp_pose`**；异常或用户要求回退时用 **`back_to_start_pose`**。
6. **顺序双目标**（仅当 `userTarget` 要求 **先后对准两类物体** 时启用；单目标则跳过本节）：
   - 将两个语义目标映射到 `centersByClass` 的 **两个键**（或 **同类两实例** 时按多实例规则各选一个中心，并区分先后顺序）。
   - **同一帧**内：先为 **第一个目标**按上文「多实例」规则选 `[x,y]`，再 **独立**为 **第二个目标**选点；两处像素必须与下文 JSON 中 `targets` / `steps` **一致**。
   - **缺一类、或无法稳定选出两点**：`needsUserConfirm: true`，`plan.steps` 仅为空或 `get_tcp_pose` 等保守步骤；中文写明缺失项。
   - **编排顺序**：先完整结束 **A 段**（对齐 ± 可选沿轴小步）；**随后必须**插入一步 **`return_to_initial_tcp_pose`**（`params` 可为 `{}`，位姿见 [`callfunc/initial_tcp_pose.json`](../callfunc/initial_tcp_pose.json)）；再开始 **B 段**（对齐 ± 可选靠近）。目的：减少累积误差与姿态漂移，并为对准下一物体提供一致起点。**不得**在缺少段间回初始位时直接对准 B；**不得**交错混入两套 `x,y`。
   - **「指向」**默认使用 **`align_view_by_translation`**（平移使光轴过像素）；**不**默认改用 [`align_camera_to_pixel`](../callfunc/Movement.py)（仅旋转），除非用户明确要求「只转不平移」「旋转对准」。
7. **禁止**：在无可靠深度与 RGB 内参 dict 时调用 `align_pixel_depth_translate` / `align_pixel_depth_rotate`（见 Movement 文档）。

## 决策与安全优先级（默认）

1. **先安全**：`dry_run`、小步、`stop_on_error: true`（除非用户明确要求试错继续）。
2. **再对准**：`align_view_by_translation` 优于盲目 `move_along_optical_axis`。
3. **再靠近**：仅在对准成功或用户接受风险后，沿光轴小步前进。
4. **最后**才考虑多次逼近或回待机位。

## 输出一致性要求

- 中文要点里说的目标物、选中 **中心**（v2）或框（v1）、`(x,y)`，必须与 JSON 内 `selected` / **`targets`** / `steps` 参数 **一致**。
- **双目标**时：中文须写明 **先后顺序**、**两个** `(x,y)`、**A 段结束后段间回初始位**（`return_to_initial_tcp_pose`），以及每段是否 **`move_along_optical_axis`**；JSON 须含 **`targets`**（推荐）且 `steps` 中含段间回初始位及两段对准像素与之一致。
- 不要在中文里写「已靠近 50mm」，JSON 里却写 `distance_mm: 5`。
- 写 `distance_mm` 时须与执行环境一致：**位移 mm** vs **目标测距 mm（server）**，不可混用同一数字两种语义。
- 不要输出 **多个** JSON 块；**仅一个** fenced JSON。

## 强制输出格式

始终按以下顺序输出，**只能**输出这两部分。

### 第一部分：中文策略要点

写 **3 到 8 条** 简短中文要点，必须覆盖：

- 如何从 `userTarget` 映射到所选 **类名键**（v2）或 `class_name`（v1），以及多实例时的 **选点规则**。
- **单目标**：所选 **像素中心** `(x,y)`。**顺序双目标**：**两个**像素中心、**先 A 后 B** 的顺序，以及 **A 与 B 之间须先回初始位**（`return_to_initial_tcp_pose`）。
- 安全与执行顺序（是否先 dry_run、每步最大靠近距离）；双目标时说明 **A 段与 B 段**各自是否靠近，并明确 **段间回初始位**。
- 若证据不足，明确写 **保守** 做法（例如只对准不靠近、或 `needsUserConfirm`）。

### 第二部分：JSON 运动计划块

在要点之后，输出 **一个** fenced `json` 代码块。外层结构 **固定** 为：

```json
{
  "schemaVersion": "run-xarm-motion-plan/v1",
  "summary": "一句中文概括本计划",
  "needsUserConfirm": false,
  "selected": {
    "class_name": "apple",
    "instance_index": 0,
    "center": [687.43, 313.47],
    "confidence": null,
    "xyxy": null
  },
  "target_pixel": { "x": 687.43, "y": 313.47 },
  "targets": null,
  "plan": {
    "stop_on_error": true,
    "steps": []
  }
}
```

`selected` 字段说明：

- **v2**：`class_name` 与 `centersByClass` 的键一致；`center` 为选中的 `[x,y]`；`instance_index` 为该键下列表中的下标；无置信度时 **`confidence` / `xyxy` 置 `null`**。
- **v1**：可填 `confidence` 与 `xyxy`，`center` 可与 `target_pixel` 一致或省略由执行器推断。
- **`target_pixel`**：与 **第一个（主）目标** 对齐；与旧版单目标消费者兼容。

**可选字段 `targets`（顺序双目标时推荐填写）**：

- 类型：`null`（单目标）或 **有序数组**，每项形如 `{ "order": 1, "class_name": "apple", "instance_index": 0, "center": [x, y] }`（`order` 从 1 递增）。
- 须与 `plan.steps` 中两段 **`align_view_by_translation`** 的 `x`,`y` **一致**（段间 **`return_to_initial_tcp_pose`** 不改变像素字段）。仅依赖 `steps`、不写 `targets` 亦可，但 **推荐** 填写 `targets` 便于审计。

### `plan.steps` 规则

- 每项为 `{ "action": string, "params": object }`，与 [`ACTION_HANDLERS`](../callfunc/tcp_pose_runner.py) 键名一致。
- **`params` 内不得包含 `arm`**。
- 常用 `action`：`get_tcp_pose`、`align_view_by_translation`、`move_along_optical_axis`、`return_to_initial_tcp_pose`、`back_to_start_pose`。顺序双目标时 **A 段结束后、B 段开始前**须编排 **`return_to_initial_tcp_pose`**（[`tcp_pose_runner`](../callfunc/tcp_pose_runner.py) 已注册）。
- `align_view_by_translation` 的 `params` 使用键 **`x`/`y`**（像素），与 `Movement` 一致。

### `move_along_optical_axis` 与执行环境

同一 `action` 由是否注册深度相机（[`callfunc/plan_depth_camera`](../callfunc/plan_depth_camera.py)，[`server/main.py`](../server/main.py) 在 `RealSenseRgbUdpDepth.start()` 后 `set_plan_depth_camera(cam)`）决定 [`Movement.move_along_optical_axis`](../callfunc/Movement.py) 的语义：

| 执行环境 | `distance_mm` 含义 | 常用 `params` |
|----------|-------------------|---------------|
| **未注册深度源**（如 `python test-tool/run_tcp_pose_plan.py …`） | 沿光轴 **单次位移**（毫米），TCP 姿态不变 | `backward`、`dry_run`、`speed`、`wait`、`R_cam_in_tcp` |
| **已注册深度源**（`server/main.py` + 同进程 RealSense） | **目标测距**（毫米）：默认或给定 `(u,v)` 处读深度，小步闭环直至 `tolerance_mm` 内，**达标即停** | 同上；另可 `u`/`v`、`step_mm`（默认 5）、`tolerance_mm`（默认 2）、`max_iterations`（默认 80） |

**本 Skill 默认**按 **位移模式** 编排（与多数本地跑 `run_tcp_pose_plan` 一致），`distance_mm` 遵守 `constraints.maxApproachMmPerStep`。**仅当**调用方明确约定计划 **只** 由 **`server/main.py`（Kafka + 已注册 RealSense）** 执行时，才用 **目标测距模式** 写 `distance_mm`，并在中文要点中写明。

### `needsUserConfirm`

- 当语义或多框无法稳定决策时为 `true`，且 `plan.steps` 应只含安全步骤（如 `get_tcp_pose`）或为空数组，**不得**擅自发出大位移对齐指令。

## 靠近幅度建议（位移模式；类比 play-game 参数幅度）

以下仅当 **`move_along_optical_axis` 为单次位移**（未注册深度源）时适用：

| 场景 | `move_along_optical_axis.distance_mm` |
|------|----------------------------------------|
| 首次实机靠近 | 建议 **10–25** |
| 已确认对准良好 | 可到 **25–40**，仍不超过输入 `constraints.maxApproachMmPerStep` |
| 证据弱 / 深度可能不准 | **0**（不靠近）或仅 `dry_run` |

## 目标测距模式（仅 server 消费时）

- `distance_mm`：期望采样点处**稳定测距**（毫米），由执行器闭环逼近；与「单次平移多少毫米」不是同一概念。
- 建议在 `params` 中写 **`step_mm`**（如 **3–8**）限制每步位移；`u`/`v` 可与对准目标像素一致（默认图像中心）。
- 详见 [`server/README.md`](../server/README.md) 中 Kafka 计划说明。

## 证据不足时的兜底

- `needsUserConfirm: true`，`plan.steps` 为空或仅 `get_tcp_pose`。
- `summary` 写清楚缺什么证据（无匹配类、多同类中心难以区分、坐标越界等）。
- 不要把随机中心当成用户目标。

## 何时使用本 Skill

- 用户同时给出自然语言目标 + YOLO/检测 JSON（或上述固定输入包）。
- 需要生成 **run_tcp_pose_plan** 可用的 `plan` 或等价执行说明。

## 相关源文件

| 文件 | 用途 |
|------|------|
| [`callfunc/Movement.py`](../callfunc/Movement.py) | `ArmMotion`、`align_view_by_translation`、沿光轴移动；另有 `align_camera_to_pixel`（仅旋转对准，本 Skill **默认不用**） |
| [`callfunc/tcp_pose_runner.py`](../callfunc/tcp_pose_runner.py) | `ACTION_HANDLERS`、`run_tcp_pose_plan` |
| [`callfunc/doc/xarm_func.py.md`](../callfunc/doc/xarm_func.py.md) | 使能与 API 码说明 |

## 机械臂前置条件（执行器侧，非本 Skill 输出）

- `motion_enable(True)`、`set_mode(0)`、`set_state(0)`。
- RealSense 可用且手眼参数与 `DEFAULT_T_CAM_ORIGIN_IN_TCP_MM` 一致或已覆盖。

## 不要做的事

- 输出除「中文要点 + 单个 JSON 块」之外的第三段大段解释（除非调用方协议另行要求）。
- 编造不存在的 **类名键**、`centersByClass` 中的点或 `detections` 框。
- 单次 `distance_mm` 极端值或跳过对准直接长距离沿轴移动；或在 **位移模式** 下把 `distance_mm` 写成目标测距语义（或与 server 目标测距模式混淆）。

## 优秀输出示例（结构示意，v2 输入）

- 用户要「苹果」；`centersByClass.apple` 有两个中心，取 **距画面中心 (640,360) 更近** 的 `[687.43, 313.47]`（另一点更靠上缘）。
- 先 dry_run 对准再实动，再分两小步各 **20mm 沿光轴位移** 靠近（**位移模式**，适用于未注册深度源的 `run_tcp_pose_plan`）。

```json
{
  "schemaVersion": "run-xarm-motion-plan/v1",
  "summary": "选 apple 距画心较近的中心点，先 dry_run 对准再实动，再分两小步沿光轴位移靠近（每步 20mm，位移模式）。",
  "needsUserConfirm": false,
  "selected": {
    "class_name": "apple",
    "instance_index": 0,
    "center": [687.43, 313.47],
    "confidence": null,
    "xyxy": null
  },
  "target_pixel": { "x": 687.43, "y": 313.47 },
  "plan": {
    "stop_on_error": true,
    "steps": [
      { "action": "get_tcp_pose", "params": { "is_radian": false } },
      {
        "action": "align_view_by_translation",
        "params": {
          "x": 687.43,
          "y": 313.47,
          "speed": 50.0,
          "wait": true,
          "dry_run": true
        }
      },
      {
        "action": "align_view_by_translation",
        "params": {
          "x": 687.43,
          "y": 313.47,
          "speed": 50.0,
          "wait": true,
          "dry_run": false
        }
      },
      {
        "action": "move_along_optical_axis",
        "params": {
          "distance_mm": 20.0,
          "backward": false,
          "dry_run": false,
          "speed": 50.0,
          "wait": true
        }
      },
      {
        "action": "move_along_optical_axis",
        "params": {
          "distance_mm": 20.0,
          "backward": false,
          "dry_run": false,
          "speed": 50.0,
          "wait": true
        }
      },
      { "action": "get_tcp_pose", "params": { "is_radian": false } }
    ]
  }
}
```

上例中 `move_along_optical_axis` 的 `distance_mm: 20` 表示 **两次各 20mm 位移**（位移模式）。若计划 **仅** 由 `server/main.py` 执行且已注册深度源，同一字段可改为 **目标测距 mm**，并建议增加 `step_mm` / `tolerance_mm` 等（见上文「目标测距模式」）。

## 更多用例（输入与期望）

以下用例可与 [yolo-target-window.example.json](yolo-target-window.example.json) 及目录内 `example-*.json` 对照。

### 用例 A：v1 检测框列表（带置信度）

**输入要点**：`schemaVersion` 为 `run-xarm-yolo-target/v1`，`yolo.detections` 含 `xyxy`；像素中心由模型计算。

**期望**：优先选与用户语义匹配且 **`confidence` 最高** 的一条，再生成 `target_pixel` 与 `plan.steps`。

完整示例文件：[yolo-target-window.example-v1-detections.json](yolo-target-window.example-v1-detections.json)

### 用例 B：仅裸 `centersByClass`（无外层包）

**输入**：对话里用户说「对准杯子」，另附纯 JSON：

`{"cup": [[798.84, 413.09]], "apple": [[400.0, 200.0]]}`

**期望**：模型在脑中补全 `userTarget`；将整段对象视为 `yolo.centersByClass`；选 `cup` 唯一点 `(798.84, 413.09)` 生成计划。

示例文件：[yolo-target-window.example-bare-centers.json](yolo-target-window.example-bare-centers.json)

### 用例 C：同类多实例且距画心接近（应确认）

**输入**：`apple` 有两点，到 `(640,360)` 距离接近，语义上难以断言「用户指哪一个」。

**期望**：`needsUserConfirm: true`；`plan.steps` 为空或仅 `get_tcp_pose`；中文列出两个中心坐标请用户选。

示例文件：[yolo-target-window.example-ambiguous-apples.json](yolo-target-window.example-ambiguous-apples.json)

### 用例 D：只对准、不沿轴靠近

**场景**：仅需光轴过目标点，或深度不可靠。

**期望**：`plan.steps` 在 `align_view_by_translation`（可先 `dry_run` 再实动）后 **结束**，不包含 `move_along_optical_axis`；`summary` 写明「不靠近」。

### 用例 E：沿轴后退（远离场景）

**场景**：误靠太近或用户要求「退一点」。

**期望**：**位移模式**下 `move_along_optical_axis` 中 **`backward": true`**，`distance_mm` 仍取小步。**目标测距模式**（server）下接近/远离由深度误差自动决定，`backward` 可被忽略；若需「远离」语义，应把目标 `distance_mm` 调大并依赖闭环后退。

### 用例 F：结束后回待机位

**场景**：演示或任务结束需离开工作区。

**期望**：在序列末尾增加 **`back_to_start_pose`**（`params` 可为 `{}`），且中文说明已回待机。

### 用例 G：`chair` 多点且分散

**输入**：`"chair": [[172.76, 315.93], [1176.2, 581.31]]`（一角与远处另一点）。

**期望**：默认 **距画心更近** 为 `[172.76, 315.93]`；若用户说「右边那把椅子」则应结合 **x 更大** 选 `[1176.2, 581.31]`（须在中文中写明规则）；规则冲突时 `needsUserConfirm: true`。

### 用例 H：顺序双目标（先 A 再 B）

**输入**：`userTarget` 如「先指向苹果再指向杯子」或「先找到苹果对准，再找杯子对准」；同一帧 `yolo.centersByClass` 同时含 `apple` 与 `cup`，各至少一个中心（示例：`"apple": [[687.43, 313.47]]`, `"cup": [[798.84, 413.09]]`）。完整输入包见 [yolo-target-window.example-dual-target-sequential.json](yolo-target-window.example-dual-target-sequential.json)。

**期望**：

- `targets` 含 **两条**（`order` 1 为 apple，`order` 2 为 cup），像素与 **推理顺序**一致。
- `plan.steps`：**先**完成对 apple 的 `align_view_by_translation`（可先 `dry_run` 再实动），**可选**一小步 `move_along_optical_axis`（若用户仅要求「指向」可省略）；**然后**插入 **`return_to_initial_tcp_pose`**（`params`: `{}`）；**再**对 cup 重复对齐（± 可选靠近）；末尾可加 `get_tcp_pose`。
- `selected` / `target_pixel` 仍表示 **第一个目标**（apple），与旧消费者兼容。

```json
{
  "schemaVersion": "run-xarm-motion-plan/v1",
  "summary": "顺序：apple 对准后回初始位，再 cup 对准；仅指向、不沿轴靠近。",
  "needsUserConfirm": false,
  "selected": {
    "class_name": "apple",
    "instance_index": 0,
    "center": [687.43, 313.47],
    "confidence": null,
    "xyxy": null
  },
  "target_pixel": { "x": 687.43, "y": 313.47 },
  "targets": [
    {
      "order": 1,
      "class_name": "apple",
      "instance_index": 0,
      "center": [687.43, 313.47]
    },
    {
      "order": 2,
      "class_name": "cup",
      "instance_index": 0,
      "center": [798.84, 413.09]
    }
  ],
  "plan": {
    "stop_on_error": true,
    "steps": [
      { "action": "get_tcp_pose", "params": { "is_radian": false } },
      {
        "action": "align_view_by_translation",
        "params": { "x": 687.43, "y": 313.47, "speed": 50.0, "wait": true, "dry_run": true }
      },
      {
        "action": "align_view_by_translation",
        "params": { "x": 687.43, "y": 313.47, "speed": 50.0, "wait": true, "dry_run": false }
      },
      { "action": "return_to_initial_tcp_pose", "params": {} },
      {
        "action": "align_view_by_translation",
        "params": { "x": 798.84, "y": 413.09, "speed": 50.0, "wait": true, "dry_run": true }
      },
      {
        "action": "align_view_by_translation",
        "params": { "x": 798.84, "y": 413.09, "speed": 50.0, "wait": true, "dry_run": false }
      },
      { "action": "get_tcp_pose", "params": { "is_radian": false } }
    ]
  }
}
```

**注意**：[`run_tcp_pose_plan`](../callfunc/tcp_pose_runner.py) 仍可能在计划 **首尾**自动插入 `return_to_initial_tcp_pose`；上表「段间回初始位」为 **额外一步**，与首尾自动行为可同时存在；执行器按串联顺序执行即可。
