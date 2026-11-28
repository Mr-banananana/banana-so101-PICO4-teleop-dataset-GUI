# banana-so101-PICO4-teleop-dataset-GUI

SO-101 真机数据采集 GUI。仓库只包含**采集端**代码；PICO 4 遥操作服务由外部项目提供，不在本仓库内。

GUI 通过 WebSocket **订阅**遥操作服务广播的状态（关节角、夹爪、控制指令），自身不发送任何机器人控制命令。机械臂控制与全部安全门由遥操作服务负责；GUI 断线不会停止机器人，但断线期间的帧不会被记录。

---

## 功能

- **多相机预览**：USB 摄像头自动探测，支持手机 MJPEG / RTSP 推流；蓝框标出当前采集源。
- **录制控制**：`S` 开始 / `E` 保存 / `R` 丢弃 / `Q` 退出（单键、输入法开着也能用）。
- **数据格式**：LeRobot v2.1（`lerobot==0.3.3`，推荐）或 v3.0（`lerobot>=0.7`），由官方 `LeRobotDataset.create` 写出。
- **暂停段保留**：`FOLLOWING` / `ARMED` / `READY` 写入；`STOPPED` / `WAITING` 跳过并计数。
- **数据质量**：
  - 保存时校验视频帧数与动作帧数，不符默认自动丢弃并放入回收站；
  - 可配置相机延迟补偿，把画面与对应时刻的电机角度配对；
  - 数据集页支持勾选多条批量删除视频不符的轨迹；
  - 删除失败后可从回收站恢复缺失文件并重新编号为连续序号。
- **数据集管理**：新建 / 续采 / 扫描导入 / 归档；回看逐帧图像与 state/action；真机回放带本地预检与官方版本不匹配时的回退。
- **回收站位于数据集外部**：`<父目录>/_trash/<数据集名>/`，避免干扰 LeRobot 的文件计数断言。

---

## 目录

```
scripts/
  capture_gui.py / capture_gui.html   采集 GUI 服务端与单页前端（入口）
  recorder.py                         采集内核：Camera / Recorder / LeRobotSink
  dataset_manager.py                  数据集创建、续采、删除、编号修复、回收站
  dataset_browser.py                  只读回看
  camera_sources.py                   相机源注册表与探测
  runtime_env.py                      跨平台路径 / 串口 / 依赖解析
  session_discovery.py                查找外部遥操作服务会话
  act_crop.py / act_features.py       观测裁剪与数据 schema
  replay_direct.py                    官方回放版本不匹配时的回退
  motor_bus.py                        只读硬件识别
  find_gui_python.py / folder_dialog.py / check_phone_camera.py / find_phone.py
  test_*.py                           无需真机的单元测试
configs/                               运行期配置（git 忽略）；*.example.json 是格式示例
docs/                                  采集 GUI 手册与采集/回放参考
vendor/ftservo/                        固定版 Feetech SDK（回放用）
启动采集GUI.cmd / .sh                  启动脚本
```

---

## 快速开始

### 1. 安装依赖

```bash
python -m pip install "lerobot[feetech]==0.3.3"
python -m pip install -r requirements.txt
```

### 2. 准备外部遥操作服务

先在自己的遥操作服务项目中启动服务，并让 PICO 4 浏览器连接到它、授权跟随。
只有状态为 `FOLLOWING` / `ARMED` / `READY` 时 GUI 才会写入数据。
GUI 会自动从本机监听端口与会话文件发现服务；也可用 `configs/teleop.json` 指定地址（该文件不入库）。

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
- 真机回放会直接驱动串口，必须停止遥操作服务、清空工作区并把手放在急停旁。
- 遥操作状态消息超过 5 秒未到达会在采集页提示，但不会停止机器人；该段数据不会被记录。

---

## 许可

MIT，见 [LICENSE](LICENSE)。
