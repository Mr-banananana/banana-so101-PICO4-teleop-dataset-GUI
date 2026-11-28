# banana-so101-PICO4-teleop-dataset-GUI

PICO 4 遥操作 SO-101 真机、并用浏览器采集 LeRobot 训练数据的一体化工程。

本项目把三部分放进同一个仓库：

1. **遥操作服务**：PICO 4 头显姿态 → SO-101 关节指令，保留使能、急停、限速、工作空间等安全门；
2. **PICO Web 客户端**：由遥操作服务直接提供，不需要额外静态服务器；
3. **采集 GUI**：多相机预览、episode 录制/保存/回看、真机回放以及数据集修复。

GUI 只**订阅**遥操作服务的状态流，不发送控制命令。机械臂控制完全在服务进程内完成并直接读写串口，因此 GUI 断线不会停止机器人，但断线期间的帧不会被记录。

---

## 主要功能

### 采集 GUI
- 多相机实时预览：USB 摄像头自动探测，也支持手机 MJPEG / RTSP 推流；蓝框标出当前采集源。
- 录制控制：`S` 开始 / `E` 保存 / `R` 丢弃 / `Q` 退出（单键、输入法开着也能用）。
- 数据格式：LeRobot v2.1（`lerobot==0.3.3`，推荐）或 v3.0（`lerobot>=0.7`），由官方 `LeRobotDataset.create` 写出。
- 暂停段保留：`FOLLOWING` / `ARMED` / `READY` 都写入；`STOPPED` / `WAITING` 跳过并计数。
- 数据质量：
  - 保存时校验视频帧数与动作帧数，不符则**默认自动丢弃**并放入回收站（可关闭）；
  - 可配置**相机延迟补偿**，把画面与对应时刻的电机角度配对；
  - 视频不符的轨迹可在数据集页勾选多条**批量删除**；
  - 删除中途失败后，可从回收站恢复缺失文件并重新编号为连续序号。
- 数据集管理：新建 / 续采 / 扫描导入 / 归档；回看逐帧图像与 state/action；真机回放有本地预检。
- 回收站位于数据集**外部**（`<父目录>/_trash/<数据集名>/`），避免干扰 LeRobot 的文件计数断言。

### 遥操作服务
- WebSocket 状态广播、PICO 输入解析、运动学求解、夹爪控制、工作空间约束与温度保护。
- 支持真机与仿真后端；`scripts/pico_debug.py --real` 启动真机模式。

---

## 目录

```
GUI/                          本仓库根目录（所有核心代码均在此）
├── scripts/
│   ├── capture_gui.py / .html  采集 GUI 服务端与单页前端（入口）
│   ├── recorder.py             采集内核：Camera / Recorder / LeRobotSink
│   ├── dataset_manager.py      数据集创建、续采、删除、编号修复、回收站
│   ├── dataset_browser.py      只读回看
│   ├── camera_sources.py       相机源注册表与探测
│   ├── runtime_env.py          跨平台路径 / 串口 / 依赖解析
│   ├── session_discovery.py    查找遥操作服务会话
│   ├── act_crop.py / act_features.py  观测裁剪与数据 schema
│   ├── pico_*.py / preflight*.py      遥操作服务启动与自检
│   └── test_*.py               无需真机的单元测试
├── mujoco_pick_place/          PICO 遥操作服务与 SO-101 运动学
├── web/pico-teleop/            PICO 4 浏览器客户端（由服务提供）
├── assets/so101/               SO-101 校准与标记资源
├── vendor/ftservo/             固定版 Feetech SDK
├── configs/*.example.json     配置格式示例（实际运行配置不入库）
├── docs/                      采集 GUI 手册与参考资料
├── 启动采集GUI.cmd / .sh       采集 GUI 启动脚本
├── PICO真机遥操作.cmd          PICO 真机服务启动脚本（Windows）
└── requirements*.txt           Python 依赖
```

---

## 快速开始

### 1. 安装依赖

```bash
python -m pip install "lerobot[feetech]==0.3.3"
python -m pip install -r requirements.txt
python -m pip install -r requirements-pico-teleop.txt
```

遥操作服务需要 Python 3.12 与 Feetech SDK；Windows 下先运行
`scripts/prepare_pico_env.cmd` 创建 `.venv-so101-hardware`。

### 2. 启动遥操作服务

Windows 双击 `PICO真机遥操作.cmd`，或：

```bash
python -m scripts.pico_debug --real
```

服务会在本机启动 HTTP/WebSocket 端口并打印访问地址。用 PICO 4 浏览器打开该地址，
按页面说明授权手柄跟随。只有状态为 `FOLLOWING` / `ARMED` / `READY` 时才会写入数据。

### 3. 启动采集 GUI

```bash
python -m scripts.capture_gui --port 8765
```

Windows 双击 `启动采集GUI.cmd`；Linux/macOS 执行 `./启动采集GUI.sh`。
浏览器打开 `http://127.0.0.1:8765/`。

首次使用：在「摄像头」页添加采集源 → 在「数据集」页新建数据集 → 回到「采集」页按 `S`。

启动脚本会自动寻找带 OpenCV / numpy / LeRobot 的解释器。如需固定环境，设置
`SO101_PYTHON` 环境变量，或在本目录写 `python_path.txt`（已忽略，不会入库）。

---

## 配置与隐私

仓库只包含 `configs/*.example.json`。下列文件由本机生成并已被 `.gitignore` 排除：

- `configs/cameras.json`：相机地址（可能包含局域网 IP）；
- `configs/datasets.json`：本机数据集路径；
- `configs/teleop.json`：会话 WebSocket 链接与 token；
- `python_path.txt`：本机 Python 路径；
- `data/`、`artifacts/`、`_trash/`：采集数据与临时文件。

请勿把上述文件提交到公开仓库。

---

## 测试

不需要真机、不需要相机：

```bash
python -m scripts.test_camera_sources    # 40 项
python -m scripts.test_dataset_manager   # 117 项
python -m scripts.test_capture_gui       # 282 项，合成模式起真实 HTTP 服务
```

测试会在 `data/` 与 `artifacts/` 下创建临时数据，结束后自动清理。

---

## 安全说明

- 采集 GUI 对机器人**只读**：不发送任何关节控制指令。
- 遥操作服务保留全部安全门；真机回放会绕过部分门，必须停止遥操作服务、清空工作区并把手放在急停旁。
- `FOLLOWING` 之外的状态不会被记录；遥操作数据流中断超过 5 秒会在采集页提示，但不会停止机器人。

---

## 许可

MIT，见 [LICENSE](LICENSE)。
