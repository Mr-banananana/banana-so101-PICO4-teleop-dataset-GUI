# 采集 GUI 使用说明

## 为什么自己实现（而不是用现成的）

调研结论（2026-11-20）：

| 方案 | 能否用于本项目 | 结论 |
| --- | --- | --- |
| **LeLab**（LeRobot 官方 GUI） | ❌ | 绑定 lerobot **v0.7.0（v3 数据）**，且只支持 SO-101 leader 臂 + 本地相机；本项目是 PICO4 + 手机 MJPEG + 旁路订阅 + **v2.1 训练环境**，不兼容 |
| **TheWisp/lerobot GUI** | ❌ | 第三方 fork，同样自带记录循环，需换整套 lerobot，动现有链路风险大 |
| **rerun 官方 viz** | ✅ 回看可用 | 只做回看，不做采集；已在用（`lerobot_dataset_viz`） |
| **自写轻量 GUI** | ✅ | 包装现有采集器核心，不改数据链路，兼容 v2.1，零新依赖 |

结论：**回看用官方 rerun，采集用自写轻量 GUI**（复用 `Recorder` + `LeRobotSink` + session 发现，不重写数据写入）。

## 启动

双击 `遥操作项目/启动采集GUI.cmd`。**浏览器会在页面真正就绪后自动打开**（不再出现「localhost 拒绝连接」），地址固定用 `http://127.0.0.1:8765/`（服务只绑 IPv4，`localhost` 在 Windows 可能先解析到 `::1`）。

冷启动实测：**约 1.4 秒页面可访问**。启动路径刻意不加载 lerobot/torch（那是 6~8 秒的大头），改为：
- 版本号从当前数据集 `meta/info.json` 即时读取（毫秒级）；
- lerobot/torch 放到后台线程**预热**，用户戴 PICO、摆盒子的几秒里就加载完，点「开始采集」零延迟。

**关于启动脚本的编码**：`.cmd` 文件已写成纯 ASCII，并通过 `C:\lerobot-act`（指向 `D:\WORK\Codex\project\世界模型\.venv-act` 的目录 junction）引用 Python，避开中文路径导致的 `%~dp0 was not recognized` 之类错误。若 junction 丢失，重建命令：
```powershell
New-Item -ItemType Junction -Path C:\lerobot-act -Target "D:\WORK\Codex\project\世界模型\.venv-act"
```

**GUI 不做任何遥操作前置检查**：你能不能操作机械臂，你自己最清楚。GUI 只负责订阅状态帧、写数据、回看、回放，不判断、不拦截、不弹「未就绪」。真机服务、PICO 授权、手机推流请在 PICO / 手机上确认即可。相机推流连不上时也只是静默退避重连（首次在窗口里给一行提示），不影响采集。

手动启动（可改参数）：
```powershell
& "C:\lerobot-act\Scripts\python.exe" -m scripts.capture_gui --camera-url http://<phone-ip>:8080/stream --dataset-root data/so101_box_a --repo-id user/so101_box_a --port 8765
```
加 `--no-browser` 则不自动开浏览器（无头 / 脚本化场景）。

## 五个标签页

1. **采集**（默认打开）：所有已启用相机的**多画面网格** + 关节状态 + 开始/保存/丢弃/退出按钮（快捷键 s/e/r/q）；蓝框标记当前采集源，顶部显示**当前采集目标数据集**
2. **摄像头**：扫描本机 USB 摄像头、手动添加在线推流地址、设为采集源、测试/启用/删除（见下节）
3. **数据集**：新建/导入/扫描/切换/归档数据集，决定数据写到哪个文件夹（见下节）
4. **回看轨迹**：选数据集/轨迹 → 滑块或播放键逐帧浏览，同步显示该帧 state/action。**只读，不碰机器人**
5. **回放轨迹**：调官方 `lerobot-replay` 让真实机械臂重演轨迹。**危险操作**：带安全确认勾选（必须先停遥操作服务、清工作区、手在急停旁），未勾选时按钮禁用

## 界面功能

- **实时画面**：手机相机，已按 workspace 预设裁剪（与训练观测一致）；走 MJPEG 流式推送（见下节），低延迟
- **状态面板**：遥操作状态（FOLLOWING/WAITING）、数据格式版本、当前 episode、本条/累计帧数、丢弃帧
- **关节状态**：5 个关节角度 + 夹爪开合
- **数据集列表**：路径、条数、帧数、版本、磁盘占用、状态标签（可录制/空/不完整/缺失）
- **逐帧回看**：直接从 parquet 读 episode 索引（不逐帧解码视频），2000+ 帧数据集也能秒开

## 多摄像头接入与管理（2026-11-22 新增）

参考开源方案设计，不重复造轮子：LeRobot 的 `lerobot-find-cameras` / `--robot.cameras` 字典约定（相机按**位置**命名 top/wrist/front、有 type + address、OpenCV index 不稳定需可重绑）、SO-101 Robotic Arm Lab 的「自动发现所有 USB 相机 + MJPEG 多画面 + 相机顺序对调」、以及 MJPEG `multipart/x-mixed-replace` 每路一个 URL 的标准浏览器方案。

- **自动发现**：「摄像头」页点「扫描 USB 摄像头」→ 用 OpenCV 逐个 index 探测（Windows 用 DirectShow 后端绕开 MSMF 卡死），**必须能读到一帧才算可用**（有些驱动 isOpened() 为真但不出图），每路探测带超时不会卡死界面。列表显示序号/分辨率/后端，点「添加」即加入画面。
- **在线推流**：填名称 + `http(s)://` / `rtsp://` / `rtmp://` 地址添加（网络相机走 FFmpeg）；本地相机填数字索引（如 0）或 `/dev/videoN` 路径。地址做校验，重复地址自动去重。
- **多画面实时预览**：采集页网格显示所有已启用相机（`grid-template-columns: auto-fill`，自适应列数），每路独立 `MJPEG` 长连接 `/preview.mjpg?cam=<id>`，服务端一帧缓冲 + 推流，浏览器零 JS 解码、低延迟；某路不支持 multipart 时单独回退到该路的 `/preview.jpg?cam=<id>` 轮询。**增删相机不重启 GUI**，预览线程实时增减。
- **采集源选择**：任一路点「设为采集源」，决定**写入数据集的那一路画面**。切换会重建采集器（录制中禁止切换），下次开始采集生效。
- **配置持久化**：`configs/cameras.json` 记住所有相机与当前采集源，重启 GUI 自动恢复；首次启动用 `--camera-url` 播种默认网络源，兼容旧用法。不同用户/电脑各配各的，无需改代码。

**设计边界（重要）**：ACT 训练/部署的观测是**单张 480×480** 图（`act_features.py` 的 `observation.images.cam_front`）。多相机只用于**实时监视 + 选择采集源**，写入数据集的始终是一路 `cam_front`。若真要录多相机（如 top+wrist 双视角训练），需要改 feature schema、训练输入维度和部署代码——那是独立的一项工作，本实现刻意不动，以保证训练链路兼容。

## 预览画面延迟：会不会影响采集？怎么降低（2026-11-22）

**结论：预览延迟完全不影响采集到的数据。** 两条链路彼此独立：

| | 数据写入链路（采集） | GUI 预览链路（只看） |
| --- | --- | --- |
| 相机 | `Recorder` 自己的 `cv2.VideoCapture` | `preview_loop` 另一个独立的 `cv2.VideoCapture` |
| 帧去向 | 按 `time.time()` 存进 16 帧缓冲，`on_status()` 用 WebSocket 状态到达时间挑最近帧（`MAX_FRAME_AGE=0.08s`）写入数据集 | 编码成 JPEG 发给浏览器显示，**从不参与写数据** |
| 数据 | state/action 来自遥操作 WebSocket | 无 |

GUI 只在遥操作 status 到达时多做一次「读计数更新 UI」的只读锁，写入路径与命令行完全一致（实测纯采集 132 帧 vs GUI 134 帧/8s，差异是噪声）。两个相机读同一个手机 MJPEG 流，手机 WiFi 弱时略微增加带宽，但实测不影响采帧。

**之前「延迟很高」的两个真因（都在预览链路）**：
1. **OpenCV/FFmpeg 缓冲积压**：`preview_loop` 成功读帧后固定 `sleep(0.05)`（~20fps）慢于手机推流 30fps，内部队列越积越多，`read()` 总返回**最旧的帧**，延迟随时间不断变大——这是最主要的元凶。
2. **前端 120ms 轮询**：`setInterval(...,120)` 每 120ms 拉一次 `/preview.jpg`，天生叠加 0~120ms，还每帧新建一次 HTTP 连接。JPEG 编码本身只 ~0.8ms，可忽略。

**本轮优化（只动预览链路，采集逻辑零改动）**：
- **1 帧缓冲**：`cv2.CAP_PROP_BUFFERSIZE=1`，让 FFmpeg 丢弃旧帧、只留最新帧（采集相机也加了同样的延迟 hint，不改写入逻辑与配对规则）。
- **去掉固定 sleep**：真实模式下 `read()` 本身阻塞等下一帧，消费速度自然跟推流一致，不再积压；仅保留 60fps 上限防止"缓存帧瞬间返回"时空转。
- **MJPEG 流式推送**：新增 `/preview.mjpg`（`multipart/x-mixed-replace`），浏览器只开**一个**长连接，摄像头每产一帧立刻推下去，用 `Condition + 帧序号` 精确唤醒、无忙等、无重复帧；客户端断开自动收线程。`/preview.jpg` 保留给不支持 multipart 的浏览器/代理做轮询兜底（3 秒没渲染出帧就自动切回）。

**实测**（真实 HTTP 服务 + 受控帧，`artifacts/_latency_bench.py` 基准）：

| 指标 | 旧（120ms 轮询） | 新（流式推送） |
| --- | --- | --- |
| 帧产出 → 客户端收到 | 平均 60ms / 最坏 120ms | **0.19–0.27ms（8/8 帧全达）** |
| 每帧 HTTP 连接 | 1 次新连接 | 0（复用长连接） |
| 延迟随时间累积 | 会（缓冲积压） | 不会 |

> 端到端总延迟还包含手机端编码与 WiFi 传输（这一段由手机推流 App 决定，GUI 无法控制）；本次消除的是 GUI 侧可优化的那一大截。若仍觉得慢，优先检查手机推流 App 的分辨率/帧率设置和 WiFi 信号。

## 数据集管理（2026-11-21 新增）

参考 LeRobot 官方约定实现，**不发明新格式**：以 `meta/info.json` 为唯一依据；创建 = `LeRobotDataset.create`，续录 = 官方 `resume` 模式（0.3.3 无 `resume()`，等价地实例化 `LeRobotDataset(repo_id, root)` 后继续 `add_frame`/`save_episode`），删除 = 移到 `_trash/` 而非硬删。

- **在指定位置创建**：填名称、父目录（可绝对路径，如 `D:\datasets`）、fps、任务描述、repo_id。目录不存在会自动创建；同名已存在需勾选「复用已有数据集」，否则拒绝覆盖。
- **决定数据存到哪**：列表里点「设为当前」即可切换采集目标，**运行中会实时换 sink 而无需重启 GUI**；切换前会校验数据集版本与 schema（480×480 单相机），不兼容直接拒绝。
- **续录不会覆盖**：重启 GUI 或重新打开旧数据集时，`episode_index` 从 `meta.total_episodes` 继续，parquet/mp4 一条一个文件，info.json 计数累加。已实测 2 条 → 续录 1 条 → 3 个 parquet / 3 个 mp4 / `splits={"train":"0:3"}`，回看能读到第 3 条。
- **导入 / 扫描**：可把项目外的 LeRobot 数据集路径登记进列表，或扫描任意目录；只登记路径，不复制、不移动数据。
- **归档**：把目录移到同级 `_trash/<名称>-<时间戳>/`，可手动恢复；当前正在写入的数据集禁止归档，录制中禁止切换/归档。
- **注册表**：`configs/datasets.json` 记录数据集路径、repo_id、任务、上次使用的目标；重启 GUI 会回到上次的数据集。

> 注意：`data/so101_box_v1` 是 v3.0 数据集，与 v2.1 训练环境不兼容，切换时会被 schema 校验拒绝；请新建/切换到 v2.1 数据集再采集。

## 自动化测试

```powershell
& "C:\lerobot-act\Scripts\python.exe" -m scripts.test_camera_sources
& "C:\lerobot-act\Scripts\python.exe" -m scripts.test_capture_gui
& "C:\lerobot-act\Scripts\python.exe" -m scripts.test_dataset_manager
```
synthetic + dry-run 模式，**摄像头源 40 + GUI 148 + 数据集管理 85，共 273 项全通过**（2026-11-22）。覆盖：
- **摄像头源（40 项）**：地址校验、注册表增删/去重/持久化/采集源回退、`ensure_default` 幂等、本地发现（注入假 cv2，只认能读到帧的、设 1 帧缓冲、释放资源）、探测成功/空流
- **A–G**（原有）：页面/状态、采集生命周期（含所有非法转换）、回看、回放安全、并发、浏览器缓存、状态镜像
- **I 数据集管理端点**（16 项）：指定位置创建、重名拒绝、复用、非法名称、导入、扫描、归档可恢复、切换目标、状态同步、录制中拒绝切换、归档当前拒绝
- **L 检查功能已移除 + 浏览器就绪**（15 项）：前置检查页/端点/诊断状态全部移除、`/preflight*` 与 `/connection*` 返回 404、`connect_once` 不做健康探测、浏览器只在页面 200 后打开且仅一次
- **M 快速启动**（9 项）：即时版本号读取、回退默认、`main()` 启动路径无阻塞 lerobot import、后台预热线程、IPv4 绑定、`--no-browser`、预热幂等与版本刷新
- **N 预览低延迟**（15 项）：MJPEG 流格式/持续推帧/JPEG 有效性/无重复帧/断连回收、`/preview.jpg` 兜底、`Condition+帧序号`、`BUFFERSIZE=1`、真实模式无固定 sleep、前端订阅流、采集相机延迟 hint、**采集配对逻辑零改动**
- **O 多摄像头**（22 项）：`/cameras` 播种/结构、增删/去重/rtsp/非法地址拒绝、采集源选择与 `is_capture`、重命名/停用/探测、独立预览流、单相机 schema 不变、录制参数解析、移除后采集源回退、前端摄像头页、注册表隔离
- **D 回放端口**（5 项）：`--robot.port` 用用户填的值（COM7 / `/dev/ttyUSB1`）而非硬编码 COM3、平台默认、错误信息带官方输出末行、前端端口默认值
- **P 快捷键与回看**（9 项）：快捷键用 `e.code`（IME 安全）、e→save/s→start 映射、输入法/修饰键防护、输入框排除；回看单请求 blob URL、不再双请求、丢弃过期响应、串行播放、object URL 释放
- **Q 机器人检测与回放预检**（10 项）：串口枚举只读、复用六轴电机识别、不驱动任何电机、浅层检测结构化结果、预检通过/越界轨迹/不存在串口、预检本地无副作用、UI 检测按钮、`/replay/detect` 端点
- **R 回放子进程 SDK 环境**（5 项）：`replay_env()` 前置注入 vendored `ftservo`、保留原 PYTHONPATH/其他变量、子进程实际使用它、SDK 文件确实存在
- **数据集管理器**（10 组）：名称/路径校验、注册表持久化、创建/复用/空目录回收、列表与实时统计、**续录追加 + parquet/mp4 校验 + 回看读取**、版本/schema 守卫、导入、归档、空数据集处理、按名称/路径/repo_id 查找

回放用 mock worker（不驱动真实电机、不依赖网络）；真实回放需按 `真机回放操作指南.md`。测试用临时夹具，自动清理。

**本轮（2026-11-21）修复的问题**：
1. **遥操作检查又慢又误判** → 整套前置检查 / 连接诊断 / 自动重连守护**直接删除**；GUI 不再判断能不能操作机械臂，只保留底层 WebSocket 状态订阅（采集数据流）
2. **启动先弹「localhost 拒绝连接」、要等好几秒** → 删除 `.cmd` 里提前开浏览器的调用，改由 Python 在 HTTP 就绪后自动打开，统一 `127.0.0.1`
3. **启动慢的真正大头（6~8s）** → `main()` 里同步 `import lerobot`（连带 torch）读版本号；改为从 `meta/info.json` 即时读版本 + 后台线程预热 lerobot。实测 time-to-first-page **6.07s → 1.44s**，且「开始采集」二次 import 0s
4. **相机推流刷屏报错** → 静默 FFmpeg/OpenCV 的 tcp 报错，读失败退避重连，只在首次给一行提示

## 采集流程（GUI 版）

1. PICO 真机服务已起、PICO 已授权（FOLLOWING）、手机推流在跑——**这些你自己在设备上确认**，GUI 不拦你
2. 状态栏 `FOLLOWING`、后端 `so101_real` → 就绪
3. 在「数据集」页确认/新建当前目标（默认 `data/so101_box_a`）
4. 桌面放好小盒子 → 点「开始采集」(s)
5. PICO 里做抓取放入（空行程快、接触段慢）
6. 成功点「结束并保存」(e)，失败点「丢弃本条」(r)
7. 重复至 50–100 条 → 点「退出并收尾」(q)
8. 数据一条一文件（v2.1 per-episode parquet + mp4）；**下次重启 GUI 会在同一数据集继续追加**，不会覆盖已有轨迹

> v2.1 没有 `finalize()`，`save_episode()` 立即落盘；v3 才需要 finalize。退出时若仍在录制会自动保存当前 episode。

## 数据集合规复核（采集侧职责）

采集的职责是产出**能被 LeRobot 框架正确加载**的数据集。用现成工具 `scripts/verify_act_dataset.py` 复核，不要另写：

```powershell
& "C:\lerobot-act\Scripts\python.exe" -m scripts.verify_act_dataset --root data/so101_box_a --strict
```

两级检查：**结构**（目录、`info.json`、stats 文件按版本、parquet/mp4 分片）+ **语义**（用 `LeRobotDataset` 官方加载器读取，核对 episodes/frames、字段、state/action shape、采样帧数值有限性、图像值域）。`--strict` 要求在训练环境里真正加载；不带则 lerobot 缺失时跳过语义检查。

> 本轮修了该工具两个让它**从未真正执行语义检查**的 bug：① 导入路径写错（`from lerobot.datasets import LeRobotDataset` 在 0.3.3 不存在，现改为复用 `dataset_browser.load_dataset()`）；② stats 文件名按 v3 写死，v2.1 产出的是 `episodes_stats.jsonl`，已按版本兼容。现在严格复核一支 v2.1 采集数据会输出 `episodes=2 frames=6`、字段齐全、采样帧通过。
>
> 版本注意：v3.0 数据集（如 `data/so101_box_v1`）与 v2.1 训练环境不兼容，复核会明确提示「需在 v3 环境复核」——这是版本差异，不是数据损坏。

## 回看与回放

**本轮（2026-11-22）修复的三个「不好用」问题**：

1. **按 E 保存没反应、只有鼠标能点**：快捷键用的是 `e.key`，中文输入法激活时 `e.key` 变成 `Process`，`'e'` 永远匹配不上（`'s'` 恰好在英文状态测过所以"能用"）。改为用**物理键位 `e.code`**（`KeyS`/`KeyE`/`KeyR`/`KeyQ`）判定，输入法无关，`e.key` 仅作兜底；同时屏蔽输入框/修饰键、加 `preventDefault`。
2. **回看播放卡卡的**：不是数据问题（实测后端单帧解码仅 18–22ms）。真因是前端 `showFrame()` **每帧发两次 HTTP 请求**——先 `fetch()` 读 X-State/X-Action 头（服务端解码一次），再把 `img.src` 设成另一个带 `&t=` 的 URL（服务端又解码一次）。改为**单次 fetch 拿 JPEG blob + 头**，用 `URL.createObjectURL` 显示，播放改**串行调度**（等上一帧到达再排下一帧，避免请求堆积），并丢弃过期响应。实测单次请求 **33.5ms** 同时拿到图像和数据，流畅度翻倍。
3. **回放轨迹不可用**：前端输入框明明能填串口，后端 `build_replay_command()` 却**硬编码 `COM3` 完全忽略**，换了串口就失败；且失败只显示「rc=1」看不到原因。改为串口从输入 > `--replay-port` 参数 > 平台默认解析并透传给官方命令；错误信息带上官方工具的最后一行输出；前端默认端口改成 `COM3`（原来是 Linux 的 `/dev/ttyACM0`）。

> 回放仍需注意（不是 bug，是使用条件）：必须**先停 PICO 遥操作服务**（否则抢同一串口）、数据集版本需为 v2.1、标定文件 `~/.cache/huggingface/lerobot/calibration/robots/so_follower/so101_replay.json` 需存在（已确认在本机）。现在失败会明确告诉你卡在哪。

**自动检测机器人（2026-11-22 新增）**：回放页有两个按钮——
- **自动检测机器人**：只读枚举本机串口，用 CH340/CH343/FTDI 等 VID/PID 特征找出 SO101 控制板，找到唯一候选就自动填入串口框。不触碰电机，遥操作服务开着也能用。
- **深度识别**：会打开候选串口、用项目已验证的 `pico_hardware_check.discover_motor_bus()` 只读探测六轴电机寄存器（ID1–6、型号、位置模式、供电），确认哪一串是真的机械臂。**会短暂占用串口，需先停遥操作服务**；只读取证，不改扭矩、不运动。

两处实现都复用现有模块（`pico_hardware_check`），没有重写串口协议。实测本机：浅层检测找到 `COM3`（CH343, `1A86:55D3`），深度识别确认 `COM3` 是 SO101 六轴总线（12V 供电）。

**回放预检**：点「开始真实回放」后、启动危险命令**之前**，先做纯本地检查（不碰电机）：数据集版本是否 v2.1、是否有可回放轨迹、轨迹编号是否越界、标定文件是否存在、串口当前是否真存在。任一项不满足就直接告诉你原因，不再让官方命令闷头失败。实测能正确拦住「轨迹 99 越界」「串口 COM99 不存在」「v3 数据集版本不符」。

**`ModuleNotFoundError: No module named 'scservo_sdk'` 的根因与修复（2026-11-22）**：固定版本的 FTServo SDK（`scservo_sdk`）只随项目放在 `vendor/ftservo/`，**没装进 `C:\lerobot-act` 环境**。官方 `lerobot-replay` 是独立进程，连机械臂时 `lerobot.motors.feetech` 才延迟导入这个 SDK，于是报这个错——自动检测/预检都过了也照样失败。修复：回放子进程启动时用 `replay_env()` 把 `vendor/ftservo` 前置注入 `PYTHONPATH`（复用 `pico_hardware_check.ROOT` 定位、保留原有 PYTHONPATH/其他变量）。实测该 env 下子进程能成功 `import scservo_sdk`。以后遇到同类"官方工具找不到项目 vendor 模块"的错误，思路一致：给子进程补 PYTHONPATH。

- **快速逐帧回看**：GUI 的「回看轨迹」标签页，直接在浏览器里滑块/播放，看图像+state/action，不碰机器人。日常检查数据质量用这个。
- **完整可视化**（可选）：官方 rerun 工具，带 joint-motion trace（把路径换成「数据集」页显示的当前目标）：
```powershell
& "C:\lerobot-act\Scripts\python.exe" -m lerobot.scripts.lerobot_dataset_viz --repo-id user/so101_box_a --root data/so101_box_a --episode-index 0
```
- **真实回放**：GUI「回放轨迹」标签页 → 勾选安全确认 → 调 `lerobot-replay`。**必须先停遥操作服务**（抢串口）、清工作区、手在急停旁。机械臂自动重演记录的动作，异常立即断电。

## 技术实现

- 后端：标准库 `http.server`（ThreadingHTTPServer）+ 纯 HTML/CSS/JS，**零新增依赖**
- 线程结构：HTTP 服务主线程 + **每个相机一个预览线程**（1 帧缓冲、无积压，`preview-{id}`）+ 遥操作订阅 asyncio 线程 + 静默订阅保活线程（掉线自动重订阅，不做健康探测）+ **lerobot 预热线程**（后台一次性加载，让首次采集不卡）+ 浏览器就绪探测线程 + 每个 MJPEG 预览连接一个推送线程（`Condition` 等待新帧，客户端断开即回收）
- 预览走 `/preview.mjpg?cam=<id>`（`multipart/x-mixed-replace`）流式推送，`/preview.jpg?cam=<id>` 为兼容兜底；每路独立 `PreviewSlot`（jpeg + Condition + 帧序号），详见「预览画面延迟」一节
- 摄像头源独立模块 `scripts/camera_sources.py`（发现 + 注册表 + 地址解析，可注入假 cv2 测试），配置 `configs/cameras.json`
- 数据写入完全复用 `pico_record_act.py` 的 `Recorder` / `LeRobotSink`（v2.1/v3 自动适配）；采集相机由「采集源」决定，schema 仍单 `cam_front`
- 数据集管理独立模块 `scripts/dataset_manager.py`（注册表 + 创建/续录/归档），观测 schema 单一来源 `scripts/act_features.py`
- 命令（start/save/discard/quit）与键盘控制走同一套 Recorder 方法，行为一致
- 切换数据集时在 `episode_lock` 下原子替换 sink 并按磁盘已有条数重置计数，不重启相机线程
- 退出时若仍在录制，自动保存当前 episode，防数据丢失

## 验证状态（2026-11-22）

synthetic 模式实测（**258 项自动化测试全通过**：摄像头源 40 + GUI 148 + 数据集管理 85）：
- 首页/状态/预览/数据集/摄像头接口全部 HTTP 200；`/preflight`、`/connection` 均 404（已删除）
- start → 录制中本条帧数递增 → save/discard 计数同步正确
- 数据集创建/导入/扫描/切换/归档、续录追加、回看读取全部通过
- **多摄像头（40+22 项）**：本地发现/注册表/地址解析全通过；`/cameras*` 端点增删改查、采集源选择、rtsp、非法拒绝；两路独立 MJPEG 流实测（分别 2 帧、帧内容不同、各自 health=live）；采集源选择真实解析为本地 int 索引或网络 URL；切换采集源后 quit 仍正常
- **预览低延迟（N 组 15 项）**：`/preview.mjpg` 是 multipart 流、持续推 ≥2 帧、每帧是带 Content-Length 的真实 JPEG、无重复/无忙等、断连回收；`/preview.jpg` 兜底可用；`BUFFERSIZE=1`、真实模式无固定 50ms sleep、采集配对逻辑零改动
- **流延迟基准**：帧产出→客户端收到 0.19–0.27ms（8/8 帧），对比旧轮询平均 60ms
- **真实进程启动**：time-to-first-page 1.44s（多相机版实测 0.01s 起首页）、浏览器就绪后仅打开一次、后台预热生效（二次 import 0s）
- 真机参数 + 完整 `preview_loop` 下实时流冒烟：4 帧全部送达、JPEG 有效
- **回看单请求端到端**：单次 `/browse/frame.jpg` 同时返回 JPEG + X-State/X-Action，33.5ms（旧逻辑双请求约翻倍）；后端单帧解码实测 18–22ms，卡顿非数据问题
- **回放端口透传**：COM7 / `/dev/ttyUSB1` 正确进入 `--robot.port`，默认 COM3
- 真实回放此前已在真机上验证（707 帧、发送均值 1.42ms），GUI 不改变写入路径

真实模式未做完整采集（需 PICO 授权 + 真机服务），但数据写入路径与已验证的 `pico_record_act.py` 完全相同。

## GUI 是否引入采集延迟（2026-11-20 实测）

**结论：没有。** 同样 8 秒、同一手机流 + 虚拟遥操作服务的对照测试：

| 模式 | matched | dropped |
| --- | --- | --- |
| 纯采集器（命令行） | 132 | 104 |
| GUI 模式 | 134 | 102 |

差异 1.5%，属噪声范围。原因：GUI 只在遥操作 status 到达时多做了「读 recorder 计数更新 UI」（一把只读锁），真正的数据写入仍走 `recorder.on_status` ——和命令行模式**完全相同的代码路径**。相机预览是独立线程读同一个 MJPEG 流（手机端支持多客户端），不与记录路径竞争。

需注意：GUI 会多占一个手机流客户端（共 2 个），手机 WiFi 较弱时会略微增加带宽压力，但实测未影响采帧。若追求极致，可在采集时不打开浏览器预览页（记录器不依赖页面存在）。

## 限制

- GUI 只订阅 status、不发送控制指令——机械臂仍由 PICO4 通过遥操作服务控制，所有安全门保持生效
- 预览只用于监视，不作为记录的图像源（记录器用自己独立的相机 + WebSocket 时间戳对齐）。GUI 侧延迟已压到 ~0.2ms（流式推送），剩余延迟来自手机端编码 + WiFi，由推流 App 决定
- 数据集列表 = 注册表记录 + 默认父目录扫描，可在「数据集」页导入/扫描**任意目录**；注册表 `configs/datasets.json` 记住上次使用的目标
- 续录前会校验版本与 schema；与训练环境（v2.1、480×480 单相机）不一致的数据集会被拒绝写入，避免产出无法训练的目录
