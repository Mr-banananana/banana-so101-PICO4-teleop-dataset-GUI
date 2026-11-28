# SO-101 抓取数据采集 · 完整 SOP

> 适用：PICO4 遥操作 + 手机 WiFi 摄像头 + **LeRobotDataset v2.1** 记录器（已优化版）
> 更新：2026-11-20。**数据版本已切换为 v2.1**（匹配训练环境 lerobot 0.3.3），产出「一条 episode 一文件」，训练直接读、无需转换。
> 所有已知坑（PowerShell 语法、DHCP IP 变化、跨项目服务、竞态）已内置到步骤/脚本。
> 预期产出：50–100 条「抓小盒子→放大盒子」轨迹，可直接用于 ACT / SmolVLA 训练。

## 版本与环境（关键）

| 用途 | Python 环境 | LeRobot 版本 | 数据格式 |
| --- | --- | --- | --- |
| **采集（写数据）** | `D:\WORK\Codex\project\世界模型\.venv-act\Scripts\python.exe` | 0.3.3 | **v2.1**（一条一文件） |
| 预检/真机验收/查 IP | `遥操作项目\.venv-so101-hardware\Scripts\python.exe` | 0.7.0 | 不写数据，无所谓 |

采集器 `LeRobotSink` 会自动检测版本：检测到 v2.1 就用 `add_frame(payload, task=...)` + 每集独立文件；检测到 v3 用旧路径。**采样前必须用 `.venv-act` 跑，才能产出 v2.1**。`START_CAPTURE.cmd` 已内置正确环境。

---

## 前置条件（一次性确认）

- [ ] 机械臂接电源（串口已接）
- [ ] 手机开机、连同一 WiFi（192.168.1.x）、插充电头
- [ ] LensCast App 在推流（进程在 ≠ 服务在，锁屏后需重开）
- [ ] PICO4 充满电、戴着
- [ ] 小盒子（蓝白）+ 大盒子（白色收纳盒）在桌面已就位

---

## 阶段 0：确认设备在线（2 分钟）

所有命令在 PowerShell，工作目录：
```powershell
cd "D:\WORK\workbuddy_project\遥操作\遥操作项目"
```

**0.1 找手机 IP**（DHCP 会变，不要信任何写死的地址）：
```powershell
.\.venv-so101-hardware\Scripts\python.exe -m scripts.find_phone
```
输出示例：`[find] LensCast @ <phone-ip>  stream_active=True`。记下这个 IP。

**0.2 启动真机服务**（如果还没启动）：从 `PICO真机遥操作.cmd` 双击启动，或从任意项目启动——记录器已支持跨项目自动发现。

**0.3 预检**（4 项全 PASS 才继续）：
```powershell
.\.venv-so101-hardware\Scripts\python.exe -m scripts.preflight
```
- PASS：手机流可解码帧率、LeRobot 可导入、服务状态、输出目录可写
- 若手机流 FAIL → 回 0.1；若服务 FAIL → 回 0.2

---

## 阶段 1：真机验收（硬前置，不可跳过）

戴上 PICO4，进入透视遥操作，**按 A 授权手柄跟随**，然后：

```powershell
.\.venv-so101-hardware\Scripts\python.exe -m scripts.verify_real_arm --follow-seconds 15
```

判据：
- `ACCEPTED` + 关节运动范围非零 → 通过，继续
- `NOT ACCEPTED: never entered FOLLOWING` → PICO 没按 A 授权，授权后重跑
- `not real service found` → 服务没启动，回 0.2

> 这一步历史上是从未验收过的硬卡点。不通过绝不采集。

---

## 阶段 2：试采 5 条（验证全流程）

**2.1 启动采集器**——**推荐用 GUI**：双击 `启动采集GUI.cmd`，浏览器打开 `http://localhost:8765/`，能实时看画面、关节、帧数，用按钮/快捷键 s/e/r/q 控制，比命令行直观。详见 `采集GUI说明.md`。

或命令行方式——双击 `START_CAPTURE.cmd`（已内置 v2.1 环境 + 新目录 `so101_box_full`），或手动单行：
```powershell
& "D:\WORK\Codex\project\世界模型\.venv-act\Scripts\python.exe" -m scripts.pico_record_act --camera-url http://<phone-ip>:8080/stream --repo-id user/so101_box_full --dataset-root data/so101_box_full
```
（注意用的是 **`.venv-act`**，不是 `.venv-so101-hardware`；IP 用 0.1 查到的实际值。）

看到 `[rec] LeRobot codebase v2.1 (v2.1 per-episode files)` 和 `[rec] connected: ... backend=so101_real` 即成功。产出为 `data/so101_box_full/data/chunk-000/episode_000000.parquet` 等——**一条一文件**。

**2.2 录一条轨迹**（循环 5 次）：

| 步骤 | 在哪操作 | 动作 |
| --- | --- | --- |
| 1 | 桌面 | 小盒子放起始区（10cm 方格内换位置） |
| 2 | 终端 | 按 `s` 开始（屏幕打印 `episode N STARTED`） |
| 3 | PICO | 接近（**快**）→ 张开夹爪 → 下降（**慢**）→ 抓起 → 抬起（快）→ 移到大盒子上方 → 下降（慢）→ 松开放入 → 抬离（快） |
| 4 | 终端 | 按 `e` 保存；失败按 `r` 丢弃 |
| 5 | 终端 | 每 5 秒打印 `recording... ep_frames=N dropped=M`，确认在正常采帧 |

**2.3 退出并校验**：按 `q` 退出（脚本会阻止在录制中直接 q，必须先 e/r）。然后：
```powershell
& "D:\WORK\Codex\project\世界模型\.venv-act\Scripts\python.exe" -m scripts.verify_act_dataset --root data/so101_box_full
```
判据 `[PASS]`（注意用 v2.1 环境读 v2.1 数据）。再可视化抽查一条：
```powershell
& "D:\WORK\Codex\project\世界模型\.venv-act\Scripts\python.exe" -m lerobot.scripts.lerobot_dataset_viz --repo-id user/so101_box_full --root data/so101_box_full --episode-index 0
```
（v2.1 环境的 viz 工具路径可能不同；若报找不到模块，用 v3 环境的 viz 也能读 v2.1 数据——v3 向后兼容旧版。）
（会弹 rerun 窗口，交互式看图像+关节曲线；确认轨迹完整、画面清晰。）

**试采通过后再进入正式采集。**

---

## 阶段 3：正式采集 50–100 条

- **换目录**：确认 `START_CAPTURE.cmd` 里的 `--dataset-root` 是全新的（如 `so101_box_full`），不能是已 finalize 的旧目录（会报明确错误提示）。
- **数量**：50 条起步（约 70–80% 成功率），目标 100 条（约 80–88%），失败模式补到 150。
- **位置随机化**：小盒子在 10cm 方格内用网格覆盖，别每次同一处。
- **只存成功的**：抓空/打滑/手抖/中途停权 → 按 `r` 丢弃。10% 失败数据能让成功率掉 20–30%。
- **每 20 条回看**：抽查视频，发现质量下降立即纠正。
- **全程不变**：相机、光照、背景、大盒子位置、裁剪参数。
- **速度节奏**：空行程快、接触段慢——决定训练后机械臂快慢。

录完按 `q` 退出，自动 finalize。

---

## 阶段 4：训练（采完执行）

数据是 **LeRobotDataset v2.1**，直接用训练环境 `.venv-act`（lerobot 0.3.3）训练：

```powershell
& "D:\WORK\Codex\project\世界模型\.venv-act\Scripts\lerobot-train.exe" `
  --dataset.repo_id=user/so101_box_full `
  --dataset.root="D:\WORK\workbuddy_project\遥操作\遥操作项目\data\so101_box_full" `
  --policy.type=act --policy.device=cuda `
  --batch_size=8 --steps=50000 --num_workers=4 `
  --output_dir="outputs/train/act_so101_box"
```

SmolVLA 微调（同数据）：把 `--policy.type=act` 换成 `--policy.path=lerobot/smolvla_base`。训练前用 `lerobot-train.exe --help` 复核参数；采完后找我确认超参。

---

## 按键速查（单键，无需回车）

| 键 | 别名 | 作用 |
| --- | --- | --- |
| `s` | — | 开始录制 |
| `e` | `n` / `→` | 保存（成功） |
| `r` | `←` | 丢弃（失败） |
| `q` | `Esc` | 退出并 finalize（录制中按会先提示，防误丢） |

## 五道判据（不过就别往下）

| 环节 | 判据 |
| --- | --- |
| find_phone | 找到 LensCast，`stream_active=True` |
| preflight | `PREFLIGHT PASS` |
| verify_real_arm | `ACCEPTED` + 关节有运动 |
| verify_act_dataset | `[PASS]` |
| 每条质量 | 抓稳放准，否则 `r` |

## 红线

1. 真实采集**绝不加** `--allow-any-state`（只用于离线自测）。
2. 只在 FOLLOWING 状态采帧——帧数 0 就是没授权，先按 A。
3. 按 `q` 前必须先 `e`/`r` 结束当前条（脚本已强制）。
4. 数据集目录不能重复用——换了就换新目录名。
5. 采集中机械臂停下 = 触发安全门，排除后重授权，该条丢弃。

## 常见问题速查

| 现象 | 原因 | 解决 |
| --- | --- | --- |
| `PYTHONPATH=... 不认` | PowerShell 无此语法 | 已 .pth 化，直接跑无需前缀 |
| `\ 续行报错` | PowerShell 用反引号 | 命令都写成单行，或用一键 .cmd |
| `.ps1 无法加载` | 执行策略 | 用 `START_CAPTURE.cmd` |
| `dataset directory already exists` | 目录复用 | 换新目录名（脚本有明确提示） |
| `no session / stale session` | 服务没起或已停 | 重开真机服务，回 0.2 |
| 帧数 0 | 没进 FOLLOWING | PICO 按 A 授权 |
| `cannot reshape array` | 旧版竞态 bug | 已修复（episode_lock），不会再出现 |
