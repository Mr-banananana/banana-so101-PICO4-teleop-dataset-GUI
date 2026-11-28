# VR 遥操作 + 单手机 RGB 相机：ACT 从采集到训练全流程

> 硬件：一台 SO-101（follower）+ PICO4 VR 遥操作 + 一台手机 RGB 相机。
> 任务：抓小盒子放进大盒子。目标：产出 LeRobotDataset v3 数据集，用官方 `lerobot-train --policy.type=act` 训练。
> 结论先行：走"**旁路记录器**"路线——不动现有真机安全链路，从 PICO4 链路的 `status` 取关节状态与目标动作，从手机相机取图像，按时间戳对齐后用官方 API 写成 LeRobotDataset v3，再用官方脚本训练。

---

## 零、必须先知道的三件事

1. **单手机相机可以做，这是 LeRobot 官方 SO-101 的默认配置**。官方示例就是一台俯视 USB 相机 + 6 关节角。差别只在成功率上限：没有第二路（腕部）视角，抓取接触瞬间会被夹爪遮挡，策略只能靠数据与机位纪律弥补。受约束场景做到 60–80% 是现实预期，不是失败。
2. **不能直接用 `lerobot-record`**。官方 record 只认它原生的 teleop 设备（so101_leader / gamepad / phone / keyboard）。你的 PICO4 WebXR 是自定义链路，所以必须写一个旁路记录器，自己调 `LeRobotDataset.create()/add_frame()` 落盘——但**训练环节完全用官方脚本**，不自研算法。
3. **项目目录已改名且精简**。当前代码在 `遥操作/遥操作项目/`，`so101/` 下只剩 `kinematics.py` 与 `calibration.py`；原先的 `vision.py`（ArUco 位姿）、`session.py`（planner 插槽）已不存在。本方案不依赖它们，全部基于现存的 `pico_teleop/` 链路。

---

## 一、总体架构

VR 手柄 → PICO4 WebXR 页面 → `TeleopService`（30 Hz 控制循环）→ SO-101 follower。
记录器以 **monitor 角色旁路订阅** `TeleopService` 广播的 status，同时用独立线程读手机相机流，按时间戳配对后写数据集。这条旁路**不修改** `server.py` / `controller.py`，真机安全门（急停、接触锁定、温度/电压锁存）保持原样。

```
PICO4 手柄 ──WebXR──> TeleopService ──串口──> SO-101 follower
                          │  (30Hz status 广播，含 q_deg/gripper/command)
                          │  WebSocket monitor 旁路订阅
                          ▼
手机相机 ──MJPEG──> 相机线程(帧+时间戳) ──┐
                                        ├─> 时间对齐 ─> LeRobotDataset v3 ─> lerobot-train(ACT)
                          记录器主循环 ───┘
```

---

## 二、手机相机接入（Windows）

推荐 **IP Webcam / DroidCam 的 MJPEG HTTP 流**，PC 端直接 `cv2.VideoCapture(url)` 读帧。理由：配置最快、分辨率可控、绕开 OBS 虚拟摄像头在 Windows 上的兼容性坑。

操作步骤：
1. 手机装 IP Webcam（Android）或 DroidCam，开热点或连同一局域网，启动服务器，记下地址（如 `http://<camera-ip>:8080/video`）。
2. 手机端设 **640×480、30 fps、固定曝光、关闭自动对焦**（自动曝光会让采集与部署之间亮度漂移，是策略失效的常见原因）。
3. PC 端验证：`python -c "import cv2; c=cv2.VideoCapture('http://<camera-ip>:8080/video'); print(c.isOpened(), c.get(cv2.CAP_PROP_FPS))"`。
4. 用支架把手机**刚性固定**在俯视偏前机位，能同时看到小盒子起始区、大盒子和夹爪接近路径；用胶带标记工作区，拍照存档作为采集/部署一致基准。

相机选型的现实约束：MJPEG over Wi-Fi 的帧率会抖动，实测有效帧率若低于 25 fps，会降低分辨率到 480×360 或改用 USB 连接。**图像分辨率一旦定下，整个数据集和部署必须一致**——ACT 用 ResNet18，640×480 已是约 300 个 token，1080p 会让序列长度翻数倍且训练变慢，无收益。

> 为什么不用 LeRobot 的 `OpenCVCamera`：它虽支持手机（经虚拟摄像头），但你的 teleop 不是原生设备，仍要自写记录器；直接在记录器里用 `cv2.VideoCapture(url)` 取帧、把 ndarray 喂给 `add_frame()` 更可控，也避免虚拟摄像头广告分辨率与实际不符的报错。

---

## 三、数据字段定义（写进 features 的 schema）

沿用附录 A 的 v3 格式，针对你的单相机场景收敛为 4 个字段：

| 字段 | dtype | shape | 数据来源（现有 status 字段） |
| --- | --- | --- | --- |
| `observation.state` | `float32` | `(6,)` | `status["q_deg"][:5]` + `status["gripper"]` |
| `action` | `float32` | `(6,)` | `status["command"]`（6 维目标关节角，遥操作下发值） |
| `observation.images.cam_front` | `video` | `(480, 640, 3)` | 手机帧 resize 到 640×480，RGB / uint8 |
| `task` | str | 标量 | `"Pick up the small box and place it into the big box"` |

`timestamp` / `frame_index` / `episode_index` / `task_index` 由 writer 自动生成，不要手写。

**关键：state 与 action 的来源必须固定**。state 取实测关节角（反馈），action 取遥操作目标（`command`），这正是 LeRobot SO-101 的标准定义；训练与部署必须用同一套映射。`gripper` 与 `command[5]` 的单位（原始位置或归一化）以现有链路为准，采集与部署同源即可，不要中途换算。

**关于位姿观测**：当前项目已无 `vision.py`，无法复用 ArUco 位姿。若纯 RGB 单相机在抓取阶段不稳，增强项是恢复一个 ArUco marker（贴在小盒子上）+ 复用旧版 `MarkerTracker` 把位姿加进 state——但那是第二阶段，先把纯视觉 baseline 跑通。

---

## 四、旁路记录器设计（核心代码）

新增脚本 `scripts/pico_record_act.py`，独立进程运行，监听本地键盘控制 episode：
- `s`：开始新 episode（记录开始）
- `e`：结束并保存当前 episode（只保存成功轨迹）
- `r`：丢弃当前 episode（抓取失败/抖动/卡住时）

### 4.1 相机线程与帧缓冲

```python
import threading, time, cv2, numpy as np
from collections import deque

URL = "http://<camera-ip>:8080/video"
frames = deque(maxlen=16)          # (t_wall, rgb_uint8_640x480)
lock = threading.Lock()

def camera_worker(stop):
    cap = cv2.VideoCapture(URL)
    try:
        while not stop.is_set():
            ok, bgr = cap.read()
            if not ok:
                time.sleep(0.02); continue
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            rgb = cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_AREA)
            with lock:
                frames.append((time.time(), rgb))   # 同一进程墙钟，与 status 到达时间对齐
    finally:
        cap.release()
```

每一控制 tick 取"离 status 到达时刻最近且不晚于它"的帧，时间差超过 80 ms 视为丢帧、跳过该 tick（宁可少采也不要错配）：

```python
def nearest_frame(t_status, max_age=0.08):
    with lock:
        if not frames: return None
        best = min(frames, key=lambda x: abs(x[0] - t_status))
    return best[1] if abs(best[0] - t_status) <= max_age else None
```

### 4.2 WebSocket 订阅控制状态

以 `?role=monitor` 连接现有服务（URL 从 `artifacts/pico-teleop/real-session.json` 的 `desktop_url` 得来，token 在内），收每条 `type="status"` 的消息。status 里已有 `q_deg`、`gripper`、`command`、`state`、`grasp_closing` 等字段（见 `controller.py:879-924`）。

```python
import asyncio, json, websockets

async def subscribe(ws_url, on_status):
    async with websockets.connect(ws_url, max_size=1<<20) as ws:
        async for raw in ws:
            msg = json.loads(raw)
            if msg.get("type") == "status":
                on_status(msg, time.time())      # 到达时刻打本地时间戳
```

### 4.3 写数据集

```python
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset
import numpy as np

FEATURES = {
    "observation.images.cam_front": {"dtype": "video", "shape": (480, 640, 3),
                                     "names": ["height", "width", "channels"]},
    "observation.state": {"dtype": "float32", "shape": (6,), "names": None},
    "action":            {"dtype": "float32", "shape": (6,), "names": None},
}
TASK = "Pick up the small box and place it into the big box"

dataset = LeRobotDataset.create(
    repo_id="<user>/so101_box_vr", root=Path("data/so101_box_vr"),
    fps=30, features=FEATURES, robot_type="so101_follower", use_videos=True,
)

recording = False
def on_status(msg, t_arrive):
    if not recording: return
    if msg["state"] != "FOLLOWING":       # 只在真实跟随时采，停权/急停瞬间不采
        return
    rgb = nearest_frame(t_arrive)
    if rgb is None: return
    state = np.r_[np.asarray(msg["q_deg"][:5], np.float32),
                  np.float32(msg["gripper"])]
    action = np.asarray(msg["command"], np.float32)
    assert state.shape == (6,) and action.shape == (6,)
    dataset.add_frame({
        "observation.state": state,
        "action": action,
        "observation.images.cam_front": rgb,
        "task": TASK,
    })
```

键盘循环负责 `recording` 开关、结束调 `dataset.save_episode()`，异常或退出时 `try/finally: dataset.finalize()`。**`finalize()` 必须调用**，否则 Parquet footer 未写、数据集不可加载。

完整脚本还应有：帧率统计（日志打印实测 fps）、丢帧计数、每 episode 帧数检查（异常长度自动标记丢弃）。这些是数据质量的第一道关。

### 4.4 挂接点选择：为什么是旁路 monitor

| 方案 | 做法 | 取舍 |
| --- | --- | --- |
| **旁路 monitor（推荐）** | 以 monitor 角色连 WebSocket 订阅 status | 不改任何真机代码；status 本就每 30Hz 广播；安全链路零风险。代价：status 经网络转发，需本地打时间戳对齐 |
| 在 `server.py:_run` 内加 hook | status 算出后直接推给 recorder | 时间戳最准；但要改真机控制代码，违背"不动安全链路"纪律 |
| 离线解析 trace JSONL | 从 `trace-*.jsonl` 抽 status | 最简单，但 trace 不含图像，无法与手机帧对齐，不可行 |

---

## 四·补充、能不能复用 LeRobot 的采集脚本

结论：**能复用，但要区分"复用哪一层"**。官方 `lerobot-record` 是设备无关的通用脚本，它只认 `--robot.type` 和 `--teleop.type` 两个参数；只要你把设备注册进去，脚本就直接能用。代价在"注册"这一步。

### 两种"复用"不是一回事

| 复用层次 | 做法 | 工作量 | 本方案是否采用 |
| --- | --- | --- | --- |
| 复用数据集 API | 自己写记录循环，调 `LeRobotDataset.create()/add_frame()/save_episode()` | 200–300 行 | **是**——已在用，零额外成本 |
| 复用 `lerobot-record` 脚本 | 把 PICO4 和你的 SO-101 各写成 LeRobot 插件，脚本自动发现 | 2 个插件包，约 300–500 行 + 版本兼容 | 否，见下方风险 |

### 官方插件机制的硬性约定

`lerobot-record` 通过包名前缀自动发现插件（`integrate_hardware` 官方文档）：
- 遥操作设备包必须命名 `lerobot_teleoperator_<name>`，机器人包命名 `lerobot_robot_<name>`；
- 配置类命名 `<Name>Config` 并 `@TeleoperatorConfig.register_subclass("<name>")`，设备类去掉 `Config` 后缀；
- 设备类实现 `Teleoperator.get_action()`（遥操作）或 `Robot` 的观察/下发接口；
- `pip install -e .` 后即可 `--teleop.type=<name>` 直接调用。社区已有 xArm、GELLO、SpaceMouse、UR5e 等大量范例，SpaceMouse 插件还专门做了 SO-101 的 `virtual_leader` 模式，把输入转成 follower 的关节角 action——与你的需求同构。

### 为什么当前不直接走插件路线

关键冲突在**控制权**。`lerobot-record` 默认每帧调用 `robot.send_action()` 下发动作，而你的真机动作是由 `TeleopService` → `TeleopController` 发出的，中间串着六道安全门：授权握手、急停、接触锁定（`grasp.py`）、温度/电压故障锁存、限速与工作区约束。让 record 脚本直接接管下发，等于绕开这套唯一验收过的保护。

官方也提供了规避模式——Reachy 2 的 VR 遥操作文档里用 `--robot.use_external_commands=false`：VR app 负责控制，LeRobot 只负责记录。但采用该模式要求你的 robot 插件支持"只观察不下发"，本身又是一层适配工作。

### 演进路径（推荐）

旁路记录器**不是死路，它本身就是插件的雏形**——`get_action`（从 status 取 command）+ `add_frame`（写数据集）正好是 `lerobot_teleoperator` 插件的核心逻辑。建议：

1. 现在：旁路记录器，最快录到数据、验证 baseline，且不动安全链路；
2. 单相机 baseline 跑通、确认要长期维护后：把记录器里的状态读取部分包装成 `lerobot_teleoperator_pico` 插件，机器人侧用 `use_external_commands` 模式保留你的安全链路；
3. 之后 `lerobot-record` 就能一条命令采集，与官方生态完全一致。

---

## 五、采集 SOP

- **数量**：50 条起步（受约束单任务约 70–80% 成功率），目标 100 条（约 80–88%），失败模式定向补到 150 条。
- **起始位置**：小盒子在 10 cm × 10 cm 标记区内随机化，姿态尽量一致；大盒子位置固定。
- **机位与光照**：全程不动相机，避开阳光直射与移动阴影，曝光锁定。
- **动作质量**：慢而稳，避免手抖（ACT 忠实模仿抖动）；夹爪先张开再接近物体（历史 bug：贴着物体闭合不触发接触锁定，会堵转→电压故障）。
- **剔除规则**：每 20 条回看一次，丢弃打滑、抓空、到位不干净、reset 不彻底、中途停权的 episode（用键盘 `r` 当场丢）。
- **只存成功轨迹**：ACT 会模仿一切录进去的行为，失败轨迹混进去直接拉低成功率。

---

## 六、训练（官方脚本）

确认数据集可加载后再训练：

```bash
python -c "from lerobot.datasets import LeRobotDataset as D; d=D('data/so101_box_vr'); print(d.num_episodes, d.num_frames, dict(d.features))"
```

```bash
lerobot-train \
  --dataset.repo_id=<user>/so101_box_vr \
  --dataset.root=data/so101_box_vr \
  --policy.type=act \
  --policy.device=cuda \
  --policy.chunk_size=50 \
  --policy.n_action_steps=10 \
  --batch_size=8 --steps=50000 \
  --output_dir=outputs/train/act_so101_box \
  --job_name=act_so101_box \
  --wandb.enable=false
```

参数依据：`chunk_size=50` 在 30 Hz 下规划约 1.7 s，覆盖一次抓取-放置；`n_action_steps=10` 保留闭环纠偏（每次预测 50 步但只执行 10 步就重新观察）；batch 8 适配 8–12 GB 显存。**state 维度由数据集自动推断，无需手设 `state_dim`**。若 50k 步 validation loss 未收敛再加到 100k。

硬件：单卡 8–12 GB 可训（RTX 3060 12 GB 约 2.5 h / 100k steps）；本机 RTX 5060 Ti 16 GB 更充裕（需 Linux/WSL2 + CUDA）。纯 CPU 不现实。

---

## 七、部署（采集训练跑通后再做）

当前精简版已无 `Session.planner` 插槽，部署需要新增一个策略执行循环：把 ACT 输出的 6 维关节角目标送进真机控制后端，同时保留 `Supervisor` 急停、`grasp.py` 接触锁定、温度/电压锁存。步骤：先 `--virtual-hardware` 验证接口 → 再低速真机 → 20 次 rollout 记成功率。**首次运行手放电源旁**，策略不会自己识别你的紧急情况。

---

## 八、风险清单

| 风险 | 后果 | 对策 |
| --- | --- | --- |
| 手机 Wi-Fi 流帧率不稳 | 帧-状态错配，ACT 学到乱序观测 | 实测 fps <25 就降分辨率/改 USB；记录器打印帧率与丢帧数，超阈值报警 |
| 相机机位/曝光漂移 | 成功率断崖（视角偏 45° 可从 0.83 掉到 0.13） | 刚性支架 + 曝光锁定 + 拍照存档；采集部署同一机位 |
| 单相机无腕部视角 | 接触瞬间遮挡，抓不起来 | 起始位置约束、数据量补足；仍不稳则第二阶段加 ArUco 位姿或腕部相机 |
| 混入失败/抖动轨迹 | 策略忠实模仿错误 | 每 20 条回看，当场 `r` 丢弃；只存 FOLLOWING 状态帧 |
| 未 finalize | 数据集不可加载 | `try/finally` 保证 finalize |
| 真机未验收就上策略 | 撞限位/夹爪堵转/电压故障 | 先 virtual-hardware；保留所有安全门 |
| state/action 来源或单位中途改变 | 训练难收敛、部署对不上 | schema 锁死；要改就重录整个数据集 |

---

## 九、LeRobot 组件复用盘点（速查）

> 判断原则：**凡是"数据怎么存、模型怎么训"→ 直接复用；凡是"硬件怎么动、控制权在谁手里"→ 用你自己的或适配**。你的真机动作由 `TeleopService` 发出且串着六道安全门，这条边界决定了大部分复用判断。

### 9.1 直接复用（零改动或极少改动）

| 组件 | 用途 | 怎么用 |
| --- | --- | --- |
| LeRobotDataset v3 格式 | 数据落盘规范 | 记录器按 schema 写 Parquet+MP4+meta |
| `LeRobotDataset.create/add_frame/save_episode/finalize` | 写数据集 API | 旁路记录器直接调用 |
| `LeRobotDataset` 加载 / `delta_timestamps` | 读数据、多帧窗口 | 训练前校验、可视化 |
| `visualize_dataset.py` / Hub Visualizer | 数据质量验收 | 回看图像与状态对齐 |
| `lerobot-edit-dataset` | 删坏片段 / 合并 / 切分 | 剔除失败 episode、合并补录数据 |
| `lerobot-train --policy.type=act` | 训练 | 一条命令，自动适配维度与相机数 |
| ACT 策略实现（`configuration_act.py`） | 网络结构 | 无需改，超参用 CLI 覆盖 |
| Hugging Face Hub / Colab / HF Jobs | 托管与云端训练 | 本机算力不足时用 |
| WandB 集成 | loss 曲线监控 | `--wandb.enable=true` |

### 9.2 适配后复用（需写一层适配）

| 组件 | 障碍 | 适配方式 |
| --- | --- | --- |
| `lerobot-record` 采集脚本 | 只认原生 teleop（leader/gamepad/phone/keyboard） | 写 `lerobot_teleoperator_pico` 插件；robot 侧用 `use_external_commands=false` 保留你的安全链路 |
| OpenCVCamera 相机抽象 | 手机 MJPEG 流 + Windows 虚拟摄像头分辨率坑 | 现阶段直接 `cv2.VideoCapture(url)` 更稳；长期可写 `lerobot_camera_` 插件 |
| `lerobot-teleoperate` | 同 record，需插件 | 插件完成后自动可用 |
| `lerobot-rollout` / `lerobot-eval` 部署 | 需标准 Robot 接口 | 把你的控制后端包成 Robot 插件，动作经安全门下发 |
| 插件发现机制（`lerobot_*_` 前缀） | 无 | 长期把记录器包装成插件，见四·补充 |
| LeLab 图形界面 | 同样受 teleop 限制 | 插件就绪后可用 |

### 9.3 不复用（用你自己的）

| 组件 | 为什么不用 |
| --- | --- |
| 官方 `SO101Follower` 驱动 | 你的真机走 `real.py` + ftservo SDK + 自定义标定，与官方舵机接口不同 |
| 官方 teleop 设备（SO-leader / phone / gamepad） | 你已有 PICO4 WebXR，重新采买/重配是倒退 |
| `TeleopController` 六道安全门 | LeRobot 没有等价物，这是你项目最有价值、唯一验收过的部分 |
| WebXR 前端 + WebSocket 服务（`server.py`） | 自定义协议，LeRobot 不认；保留它=保留安全门 |
| MuJoCo 仿真替身 / 工作 cell | 你的标定与几何，LeRobot 的仿真基准（LIBERO/MetaWorld）是别的东西 |
| 采集 episode 编排（起止、剔除规则） | 你的 SOP 贴合现场，官方按时间切分不区分成败 |

### 9.4 当前阶段的实际边界

阶段 0–3（验证→相机→记录器→采集→训练）：只用 **9.1 全部 + 9.2 的 OpenCVCamera 思路（实际直接 cv2）**，其余碰都不碰。
阶段 4 部署：才引入 9.2 的 rollout/eval 适配，且必须保留 9.3 的安全门。

---

## 十、诚实边界

- LeRobot v3 格式、`lerobot-train` 命令与超参、单相机风险均来自 2026-11 官方文档与社区实战检索，非本机实测。
- 记录器代码是**设计骨架**，尚未在本机运行验证；落地前需在 `--virtual-hardware` 或仿真档跑通 WebSocket 订阅与帧对齐。
- 现有链路的**真机端到端遥操作仍未验收**（历史日志结论）；阶段 0 的基线验证不可跳过。
- 成功率数字（50 条 70–80%、100 条 80–88%）是社区受约束场景的经验区间，实际取决于标定质量、数据一致性与机位一致性，是估计而非承诺。
