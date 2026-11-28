# SO-101 + 单固定 RGB 相机做 ACT：方案与执行路径

> 任务：抓取小盒子 → 放入大盒子。硬件：单台 SO-101（6 自由度：5 关节 + 夹爪）+ 一个固定 RGB 相机。
> 结论先行：**走"复用现有 PICO4 遥操作链路 + ArUco 位姿观测 → 产出 LeRobotDataset v3 → 官方 ACT 训练 → 策略接回 `Session.planner`"这条路**。单相机可行，但前提是必须把小盒子位姿显式喂进 `observation.state`，不能只喂 RGB 图像。

---

## 一、现有资产盘点：哪些能直接用

本工作区 `项目/` 里已经具备一套完整的、串通的软件链路，ACT 项目**不需要从零搭**：

| 资产 | 位置 | 对 ACT 的价值 |
| --- | --- | --- |
| PICO4 WebXR 遥操作（驱动真机） | `pico_teleop/*`、`web/pico-teleop/*` | 充当"leader"，用来采集示教轨迹，无需再买第二只臂 |
| 执行会话 + 策略插件位 | `so101/session.py` 的 `Session.planner.select(frames, states, desired, task)` | 训练好的 ACT 策略以此为接口接回真机闭环，安全门 `Supervisor` 仍在 |
| 单目 ArUco 位姿测量 | `so101/vision.py` 的 `MarkerTracker` | 已做相机内参 + `camera_to_world` 标定，能输出小盒子位置 + yaw。**这是单相机方案成败的关键** |
| 结构化观测构造 | `so101/vision.py` 的 `ObservationBuilder.build()` | 已把关节角、速度、夹爪、物体位姿、可见性、时延拼成向量，可直接作为 `observation.state` |
| 真机串口驱动 / 标定 / 安全锁存 | `pico_teleop/real.py`、`grasp.py`、`temperature.py` | 已有接触锁定（防夹爪堵转）、温度/电压故障锁存，采集和部署都受其保护 |
| MuJoCo 仿真替身 | `assets/workcell_so101.xml`、`simulation.py` | 可在不动真机的情况下先跑通数据管线与策略接口 |

**缺口只有一个**：没有"把示教轨迹写成标准训练数据集"的记录器，以及没有 ACT 策略实现。这两件事都有成熟现成方案，工作量可控。

关键事实：`session.py:1` 明确注释 "Observation-only SO101 execution session; offline labels live elsewhere"，`session.py:48` 的 `self.planner.select(...)` 就是官方预留给学习策略的插槽——设计者本就打算在这里接模仿学习。

---

## 二、单相机到底够不够：证据与对策

这是本任务最大的技术风险，必须先讲清楚，再谈方案。

### 2.1 文献与实战证据

- **抓取接触瞬间被遮挡，是纯固定相机的主要失败模式**。实战记录（SO-101 抓取）显示：单个俯视相机录 30 条，策略会对着目标伸手但**从未成功抓起**，原因是相机视野里根本看不到夹爪与物体的接触瞬间，模型学不到"闭合夹爪"和"视觉上的抓取成功"之间的关联；加一个夹爪特写相机后问题消失。
- **腕部相机在接触密集任务上接近必需**。robomimic 消融：去掉腕部图像后，Transport 任务相对成功率下降约 43%，真实 Can 任务从 73.3% 掉到 43.3%。LeRobot 维护者的经验法则是"人只看相机图像也能完成任务"，建议至少 2 路视角。
- **但相机"摆位"比"数量"更关键**。UMI-Glove 研究里，单头相机方案 20/25 成功，而低位固定相机只有 12/25——低位固定相机因遮挡丢了 10% 的帧。另有研究指出腕部相机在近距离会被物体表面占满、失去空间信息，反而拖累性能。
- **视角漂移是隐形杀手**。ACT 在训练视角成功率 0.83，视角偏 45° 后掉到 0.13。相机必须在采集与部署之间保持物理固定，且工作区背景/几何不能变。

### 2.2 你的独特优势：ArUco 位姿补上了单相机的短板

标准 LeRobot SO-101 数据集只录 RGB 图像 + 6 维关节角。而你的 `ObservationBuilder` 额外提供了**小盒子的显式 3D 位置 + yaw + 可见性置信度**。这意味着即使抓取瞬间图像被夹爪遮挡，策略依然能从 state 里知道"物体在哪、有没有被抓稳"——这正好补上了纯视觉单相机缺失的信号。

**因此判断**：单固定相机 + ArUco 位姿观测，对"小盒放大盒"这种受约束任务是可行的。但有两个硬性纪律：
1. 相机刚性固定，采集与部署**同一机位、同一光照、同一工作区布局**；
2. state 里必须包含物体位姿，且训练与部署用**完全相同**的观测构造代码（同一 `ObservationBuilder.build()`）。

若要进一步降低风险，可选升级：加一个夹爪特写（腕部）相机。但注意 LeRobot 的 ACT 要求所有相机图像同尺寸，且多一路视角要同步增加数据量；建议把它作为第二阶段增强，而非起步条件。

---

## 三、三条方案对比

| 维度 | 方案 1：LeRobot 官方全栈 | 方案 2（推荐）：复用现有链路 + LeRobot 格式 | 方案 3：仿真预训练 + 真机微调 |
| --- | --- | --- | --- |
| 做法 | 官方 `lerobot-record` 采数据 → `lerobot-train --policy.type=act` → `lerobot-rollout` 部署，全程官方脚本 | PICO4 遥操作采轨迹，自写记录器产出 LeRobotDataset v3，官方 ACT 训练，策略接回 `Session.planner` | MuJoCo 批量生成示教，预训练后再用真机数据微调 |
| 遥操作设备 | **不必买第二只臂**：官方原生支持 phone（WebXR）、gamepad、keyboard、SO-leader 多种 teleop | 复用现有 PICO4 WebXR | 无需遥操作 |
| 新增成本 | 0 硬件成本（用手机/手柄即可）；买 leader 臂是可选升级 | 0 硬件成本 | 0 硬件成本，但要建仿真示教生成器 |
| 复用现有资产 | 不复用 PICO4 链路与 ArUco 位姿，但数据集格式与你后续兼容 | **全部复用**（遥操作、位姿观测、安全门、仿真替身） | 复用 MuJoCo 模型 |
| 单相机风险 | 高（官方 SO-101 数据只有 RGB + 关节角，无物体位姿） | **低**（位姿进 state） | 中（sim-to-real gap） |
| 数据/训练标准度 | 最高，一条命令训练，社区资料最多 | 高（格式对齐官方，训练脚本现成） | 中，需自己衔接 |
| 主要工作量 | 装 LeRobot + 标定 + 按官方协议录数据 | 写一个记录器（~200–300 行） | 仿真示教策略 + 域随机化 |
| 适用 | **想走官方标准路线、快速验证** | 单相机要稳、要复用现有资产 | 数据瓶颈 / 有仿真基础时作增强 |

---

## 三·补充、LeRobot 官方到底开源了什么（澄清）

**是的，LeRobot 有完整的开源方案，而且 ACT 就是它的一等公民策略。** 这一点必须说清楚，因为它直接影响你该不该自己写代码。官方一次的流水线是：

```bash
pip install 'lerobot[core_scripts,feetech]'         # SO-101 采数据所需依赖
lerobot-record \                                    # 采集：官方脚本
  --robot.type=so101_follower --robot.port=/dev/ttyACM0 \
  --teleop.type=so101_leader  \                     # 也可换成 phone / gamepad / keyboard
  --dataset.repo_id=<user>/so101_box \
  --dataset.num_episodes=50 --dataset.single_task="Pick small box into big box"
lerobot-train --dataset.repo_id=<user>/so101_box --policy.type=act --policy.device=cuda   # 训练：一行命令
lerobot-rollout --robot.type=so101_follower --policy.path=<user>/act_box                   # 部署：官方脚本
```

官方当前状态（2026-11 检索）：
- ACT、Diffusion、VQ-BeT、π₀、SmolVLA 等策略全部内置，`lerobot-train` 会**自动适配数据集里的关节数、动作维度和相机数量**，无需手写网络。
- 遥操作设备原生支持 SO-100/101-leader、**phone（Android WebXR / iOS ARKit）、gamepad、keyboard**；第三方还有 Meta Quest 等插件。**一台 SO-101 就能录，不必买 leader 臂。**
- 数据集格式 LeRobotDataset v3.0（Parquet + MP4 + meta），官方提供 `LeRobotDataset.create()` / `add_frame()`、可视化、删除坏片段、合并数据集等工具。
- 官方提供中文教程（同济子豪兄 LeRobot+SO-ARM101）、Colab notebook、Hugging Face Jobs 云端训练。

**那为什么还存在"方案 2"？** 因为官方方案有两条边界，恰好踩在你的场景上：

1. **官方 observation 不含物体位姿**。标准 SO-101 数据集是 `observation.state`（6 关节角）+ `observation.images.*`（RGB）+ `action`（6 关节目标）。它假设"看图像就能判断夹爪与物体的相对位置"。你只有**一个固定相机**，而单相机在抓取接触瞬间会被夹爪遮挡——这正是第二节证据里失败的主因。你的 ArUco 位姿是官方数据里没有的额外信息，把它加进 state 需要用自定义记录器（或用官方 `LeRobotDataset` API 但自己构造 observation feature）。
2. **官方部署走 `lerobot-rollout`**，不接你现有的 `Supervisor` 安全门、`grasp.py` 接触锁定、温度/电压故障锁存。这些是你项目里已经验收过的真机保护，接回 `Session.planner` 才能继续受它们保护。

**决策建议**：
- 想先看到官方标准流程跑通、拿到 baseline → 走方案 1，用手机或手柄当 teleop，一台臂即可，零额外硬件，成就感最快。
- 单相机成功率是硬指标、且要复用已验收的安全链路 → 走方案 2，多写一个记录器，把位姿塞进 state。

两条路**训练环节完全一样**（都是官方 `lerobot-train --policy.type=act`），方案 2 并没有自研训练算法，只是改了数据采集和部署两端的接线。

**推荐方案 2**，理由：零新增硬件、最大化复用已验收的链路、ArUco 位姿原生解决单相机短板、数据集格式对齐官方后训练生态照用。方案 3 可作为数据量不足时的第二阶段增强。

---

## 四、执行路径（分阶段，每阶段有验收标准）

### 阶段 0 · 确认边界与基线（半天–1 天）

- 固定相机机位：确保能同时看到小盒子起始区、大盒子、夹爪接近路径；用胶带标记工作区，拍照存档作为"采集/部署一致"的基准。
- 确认遥操作可用：用现有 PICO4 链路把 follower 驱动到目标位姿，验证 `pico_teleop` 真机档（注意历史日志标注：真机端到端尚未验收，需先做只读 → 低速单轴接管）。
- 确认训练算力：单卡 8–12 GB 显存可训 50 条数据的 ACT（RTX 3060 12 GB 约 2.5 小时 / 100k steps；本机若用记忆中那台 RTX 5060 Ti 16 GB + WSL2 Ubuntu 更充裕）。Apple Silicon 用 `mps`，纯 CPU 不现实。
- 定义任务边界：小盒子起始位置 randomization 区域（建议 10 cm × 10 cm 内）、大盒子固定位置、单 episode 时长（15–30 s）。
- **验收**：`Session.observe()` 能稳定输出 96×96 帧 + 30 维 state + 有效 pose；遥操作可完成一次完整"抓取→放入"。

### 阶段 1 · 写数据采集器（3–5 天）

产出 LeRobotDataset v3 格式（`data/*.parquet` + `videos/observation.images.cam_front/*.mp4` + `meta/{info,stats,tasks}.json` + `meta/episodes/*`）。核心字段：

- `observation.state`：建议精简为 11 维 = 6 关节角 + 小盒子 position(3) + sin/cos(yaw)(2)。用 `ObservationBuilder.build()` 的输出切片，训练与部署共用同一函数。
- `action`：6 维目标关节角（5 关节 + 夹爪），直接取 `controller.reference`，与真机控制量一一对应。
- `observation.images.cam_front`：建议采集原始 640×480 或裁到 320×240，**不要用** `session.py:31` 那个 96×96（给位姿规划用的缩略图分辨率不够）。单相机不受"多相机同尺寸"约束。
- `timestamp/frame_index/episode_index/task_index/next.done`：按 v3 schema 填；`task_index` 对应一句自然语言任务描述，如 "Pick up the small box and place it into the big box"。

实现要点：
- 以现有 `Session` 的 `observe()` 循环为采集主循环，在每 tick 同步记录 `(state, action, rgb)`，按 episode 边界切分。
- 用 `lerobot` 的 `LeRobotDataset.create()` + `add_frame()` 写数据集（比手写 Parquet 稳妥），或按官方 v3 schema 自行落盘后用 `visualize_dataset.py` 校验。
- 先录 5 条短 episode 做格式验证。
- **验收**：`LeRobotDataset(repo_id)` 能加载，`num_episodes`、`num_frames`、`features` 正确；`visualize_dataset.py` 能回放图像与状态对齐。

### 阶段 2 · 正式采集（2–4 天）

- **数量**：50 条起步（受约束单任务 50 条约 70–80% 成功率），目标 **100 条**（约 80–88%）。失败案例针对性补录到 150 条。
- **质量规则**：
  - 小盒子起始位置在标记区域内随机化，但姿态尽量一致（除非后期要泛化旋转）；
  - 相机、光照、背景全程不变，阳光直射要避开；
  - 动作慢而稳，不要手抖（策略会忠实模仿抖动）；
  - 每 20 条回看一次，丢弃打滑、到位不干净、轨迹抖动、reset 不彻底的 episode。
- **验收**：随机抽 10 条回放，位姿标注与图像一致、无丢帧、任务完成率 100%（只保留成功轨迹）。

### 阶段 3 · 训练 ACT（半天–1 天）

```bash
lerobot-train \
  --dataset.repo_id=<你的用户名>/so101_smallbox_into_bigbox \
  --policy.type=act \
  --policy.device=cuda \
  --policy.chunk_size=100 \
  --policy.n_action_steps=50 \
  --output_dir=outputs/train/act_so101_box \
  --job_name=act_so101_box \
  --batch_size=8 --steps=50000 \
  --wandb.enable=false
```

参数依据：`chunk_size=100` 在 30 Hz 下规划约 3.3 s，覆盖一次完整抓取-放置；`n_action_steps` 取 chunk 的一半以保留闭环纠偏；batch 8 适配 8–12 GB 显存。若 validation loss 到 50k 步仍不收敛再加到 100k。参考实战配置（SO-ARM101 放置任务）常用 `chunk_size=50, n_action_steps=10, dim_model=256, n_encoder_layers=3`，可按效果微调。

- **验收**：loss 平稳下降；在留出 episode 上策略输出的关节角在合理范围（不撞限位、不发散）。

### 阶段 4 · 部署闭环（2–3 天）

- 把训练好的策略包装成 `planner` 对象，实现 `select(frames, states, desired, task) → target`，接回 `Session(backend, planner)`。策略输入用与训练完全一致的 state 切片与图像预处理。
- **保留所有安全门**：`Supervisor` 的急停、夹爪接触锁定（`grasp.py`）、温度/电压故障锁存继续生效；首次运行手放在电源旁。
- 先做低风险验证：`--virtual-hardware` 或仿真替身跑通策略接口，再上真机。
- 评估：记录 20 次 rollout 的成功率（`成功次数/总次数`）。受约束场景首轮 60–80% 属正常。
- **验收**：连续 20 次 rollout 无安全事故，成功率 ≥ 60%，记录失败模式。

### 阶段 5 · 针对性迭代（持续）

- 只补"失败模式对应的数据"：例如在起始区域边缘抓取失败，就补录边缘位置；不要盲目加量。
- 若单相机 + 位姿仍不稳，再加腕部相机（进入方案 2 的增强版）：所有 episode 需重录以补齐新视角，数据量相应上调。

---

## 五、关键决策与风险清单

| 风险 | 后果 | 对策 |
| --- | --- | --- |
| 相机机位在采集/部署间漂移 | 成功率断崖（0.83 → 0.13 量级） | 刚性支架 + 胶带标记 + 拍照存档；工作区几何固定 |
| state 只喂图像不喂物体位姿 | 接触瞬间遮挡导致抓不起来 | 必须用 `ObservationBuilder` 的位姿字段，训练/部署同一代码 |
| 示教轨迹抖动 / 失败轨迹混入 | 策略学到抖动与错误 | 每 20 条回看剔除；起始位置随机化但动作风格一致 |
| 数据量不足或视角覆盖不够 | 70% 徘徊上不去 | 50 → 100 → 150 条阶梯补录，按失败模式定向补 |
| 多相机图像尺寸不一致 | ACT 直接报错 | 若加腕部相机，统一 width/height/fps 后再录 |
| 真机未验收就上策略 | 撞限位 / 夹爪堵转 / 电压故障锁存 | 先 virtual-hardware 验证；保留 `Supervisor` 与 `grasp.py` 安全门 |
| 历史已知 bug：夹爪从贴物体开始闭合不触发接触锁定 | 堵转 → 电压故障 | 采集时夹爪先张开再抓；`grasp.py` 的 `min_travel` 证据需满足 |

---

## 六、诚实边界

- 本方案中"LeRobotDataset v3 格式 + lerobot-train + ACT 超参"来自 2026 年官方文档与社区实战检索；"单相机风险"来自公开消融研究与实战记录，均非本机实测。
- 你现有链路的**真机端到端遥操作尚未验收**（见 2026-11-05 / 11-09 日志）；阶段 0 的基线验证是硬性前置，不可跳过。
- 成功率数字（50 条 70–80%、100 条 80–88%）是社区在受约束场景的经验区间，实际取决于你的标定质量、数据一致性和部署机位一致性，属于估计而非承诺。
- ACT 会**自动从数据集推断** state/action 维度与相机数量（官方 `il_robots` 教程明确说明），无需手动设 `state_dim`；但 `stats.json` 会按列自动算 mean/std，物理量与 sin/cos 量纲不同时需检查归一化是否合理（见附录 A 第 7 条）。

---

## 附录 A · LeRobotDataset v3.0 数据格式规范（写记录器时照此实现）

> 版本：`lerobot >= 0.4.0` 内置 v3.0。v2.1（每 episode 一个文件，`tasks.jsonl` / `episodes.jsonl`）是旧格式，新数据集不要用；遇到旧数据用 `python -m lerobot.datasets.v30.convert_dataset_v21_to_v30` 转换。

### A.1 两层结构

格式分**物理存储**和**逻辑 schema**两层，写数据集时你只接触逻辑层，物理层由 API 自动生成：

- 逻辑层：每一帧是一个 dict，键为 `observation.state`、`action`、`observation.images.<相机名>`、`task`。
- 物理层：这些帧被切成 Parquet（数值）、MP4（图像）、JSON/Parquet（元数据）三类文件，多 episode 拼进同一个分片文件，靠 `meta/` 里的 offset 还原 episode 边界。

### A.2 每帧必须提供的四个字段

| 字段 | dtype | shape | 含义 |
| --- | --- | --- | --- |
| `observation.state` | `float32` | `(N,)` | 本体状态，SO-101 官方是 6（5 关节 + 夹爪）；你的方案 2 用 11 |
| `action` | `float32` | `(M,)` | 目标动作，SO-101 是 6（关节角目标，单位是度不是弧度） |
| `observation.images.<name>` | `video` 或 `image` | `(H, W, 3)` | RGB 相机帧，HWC / uint8；列名前缀必须是 `observation.images.` |
| `task` | str | 标量 | 自然语言任务描述，writer 自动映射成 `task_index` 并写入 `tasks.parquet` |

另有若干索引字段（`timestamp`、`frame_index`、`episode_index`、`index`、`next.done`）**由 writer 自动生成，不要手写**。`task` 也不要手写 `tasks.parquet`，让 writer 维护映射，否则帧行与元数据会漂移。

### A.3 创建与写入（完整骨架）

```python
from pathlib import Path
from lerobot.datasets.lerobot_dataset import LeRobotDataset
import numpy as np

FEATURES = {
    "observation.images.cam_front": {
        "dtype": "video", "shape": (480, 640, 3),
        "names": ["height", "width", "channels"],
    },
    "observation.state": {
        "dtype": "float32", "shape": (11,),
        "names": ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex",
                  "wrist_roll", "gripper", "box_x", "box_y", "box_z",
                  "box_sin_yaw", "box_cos_yaw"],
    },
    "action": {
        "dtype": "float32", "shape": (6,),
        "names": ["shoulder_pan", "shoulder_lift", "elbow_flex",
                  "wrist_flex", "wrist_roll", "gripper"],
    },
}

dataset = LeRobotDataset.create(
    repo_id="<user>/so101_smallbox_into_bigbox",
    root=Path("data/so101_box_v3"),
    fps=30, features=FEATURES, robot_type="so101_follower", use_videos=True,
)

TASK = "Pick up the small box and place it into the big box"
for episode in episodes:                      # 每个 episode 是一段完整成功示教
    for frame in episode:                     # frame 提供 state/action/rgb
        dataset.add_frame({
            "observation.state": frame.state.astype(np.float32),   # (11,)
            "action": frame.action.astype(np.float32),             # (6,)
            "observation.images.cam_front": frame.rgb,             # (H,W,3) uint8
            "task": TASK,
        })
    dataset.save_episode()                    # 落一个 episode，清空缓冲

dataset.finalize()                            # 必须！否则 Parquet footer 未写、数据集不可索引
```

关键纪律：
- `add_frame` 的键与 `features` 必须完全一致，多一个少一个都会报错。
- `save_episode()` 无参数（task 已在每帧给出）；坏片段在 save 前用 `clear_episode_buffer()` 丢弃。
- `finalize()` 在结束时**必须调用**，包括异常退出时用 `try/finally` 保证；未 finalize 的数据集 Parquet footer 缺失，无法加载。
- 写入图像是 HWC uint8；读出来是 `torch.Tensor`，形状 `[C, H, W]`、值域 `[0,1]`，训练时不要混淆。

### A.4 读取与校验

```python
from lerobot.datasets import LeRobotDataset
ds = LeRobotDataset("<user>/so101_smallbox_into_bigbox", root=Path("data/so101_box_v3"))
print(ds.num_episodes, ds.num_frames, list(ds.features.keys()))
sample = ds[0]
# sample["observation.state"]        -> tensor(11,)
# sample["action"]                   -> tensor(6,)
# sample["observation.images.cam_front"] -> tensor(3, H, W)
```

"验证数据集正确"的三件事：`num_episodes` / `num_frames` 符合预期；`features` 各 shape 与 `FEATURES` 一致；用官方 `visualize_dataset.py`（或 Hub 上的 Dataset Visualizer）回放，确认图像与 state 对齐、无丢帧。

### A.5 七个必须锁死的约束

1. **feature 名、state/action shape、fps 三项全程不变**。今天 6 维 action 明天变 8 维，训练会以极难定位的方式失败。要改维度就重录整个数据集。
2. **action 语义训练/部署一致**。SO-101 的 action 是关节角目标（单位：度），不是弧度、不是末端增量；你的 `controller.reference` 与记录时必须同源。
3. **obs 语义训练/部署一致**。`observation.state` 各维顺序、`ObservationBuilder.build()` 的切片方式，采集和 `Session.planner` 部署必须逐位相同。
4. **相机名与尺寸固定**。列名 `observation.images.cam_front` 一旦定下不能改；多相机时**所有相机必须同 H/W/fps**，ACT 不支持不同尺寸的图像栈。单相机无此约束。
5. **fps 与部署控制频率一致**（建议 30）。`chunk_size=100` 在 30 fps 下是约 3.3 秒规划时域；改 fps 会改变这个物理含义。
6. **相机机位/光照/背景跨 episode 不变**，采集与部署也不变。这是成功率的第一决定因素（见第二节证据）。
7. **检查 `stats.json` 归一化**。writer 自动算每维 mean/std，但物理量（如位置，米级）与 sin/cos（±1）量纲差异大；若发现 loss 异常，先检查这里，必要时在策略侧对 state 各维做缩放。

### A.6 数据集目录最终形态

```
so101_smallbox_into_bigbox/
├── meta/
│   ├── info.json              # 特征 schema / fps / 代码版本 / 分片路径模板
│   ├── stats.json             # 各特征 mean/std/min/max
│   ├── tasks.parquet          # 任务文本 -> task_index
│   └── episodes/chunk-000/file-000.parquet   # 每 episode 长度 / task / 偏移
├── data/chunk-000/file-000.parquet           # 帧级 state / action / 索引
└── videos/observation.images.cam_front/chunk-000/file-000.mp4
```

字段名前缀 `observation.images.` 是硬性约定——只有这个前缀的图像才会被 ACT 识别为视觉观测。

