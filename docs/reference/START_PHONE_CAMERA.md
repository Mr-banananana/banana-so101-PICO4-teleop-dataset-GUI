# 手机无线摄像头启动说明（Redmi K21 / M2012K11AC, MIUI 12.5）

目标：把手机变成 `http://<手机IP>:8080/stream` 的 MJPEG 无线摄像头，供 `pico_record_act.py --camera-url` 采集。

现状（已自动完成）：
- 手机与电脑在同一局域网；USB ADB 可选（用于安装 APK 与自动开播）。
- LensCast APK 已下载并校验（47.8 MB，`tools/apk/lenscast-arm64.apk`），也已 push 到手机 `/data/local/tmp/lenscast.apk`。
- `scripts/check_phone_camera.py` 测速脚本已就绪。

## 第 1 步：在手机上手动安装 APK（已放到下载目录）

安装包已通过 ADB 推送到手机，两个文件名都在 **文件管理 → 下载** 目录：
- `LensCast.apk`（推荐，纯英文好认）
- `LensCast-无线摄像头.apk`

直接点开 `LensCast.apk` → 按提示安装。如果 MIUI 拦截并提示「禁止安装未知来源」：
1. 安装弹窗里点「设置」→ 打开「允许安装未知应用」→ 返回重试；或
2. **设置 → 更多设置 → 开发者选项 → 打开「通过 USB 安装」**，解锁屏幕后重试。

装好后跳到第 2 步。

### 备选：电脑端一键安装脚本（若你想用 ADB 装）

MIUI 12.5 禁止静默 ADB 安装，必须先开一次开关：

1. 手机 **设置 → 我的设备 → 全部参数 → 连点「版本号」7 次**，开启开发者选项（你已开，跳过）。
2. **设置 → 更多设置 → 开发者选项**，找到并打开：
   - **「通过 USB 安装」/「USB 安装」**（Install apps via USB）——这是关键，MIUI 默认关。
   - 保持「USB 调试」开启。
3. **解锁手机屏幕并保持亮屏**。

然后电脑上执行（我已写好一键脚本）：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\install_phone_camera.ps1
```

手机若弹出「是否允许通过 USB 安装」，勾选**始终允许**并确定。脚本最后应打印 `package:com.raulshma.lenscast`。

> 如果弹窗一闪而过或安装仍失败：确认「通过 USB 安装」已开、屏幕解锁，重跑脚本一次即可。

## 第 2 步：启动 MJPEG 推流

安装后在手机上（**首次必须从 App 界面启动**，Android 前台相机权限限制）：

1. 打开 LensCast App，授予相机权限。
2. 点「开始推流 / Start streaming」。
3. **先设置相机参数再开推流**（关键，否则采集与部署亮度漂移）：
   - 分辨率 640×480（或 480×360），帧率 30
   - 曝光：手动固定（ISO 和曝光时间设为固定值，不用自动）
   - 对焦：手动 / 固定对焦距离，关自动对焦
4. 开始推流后可以锁屏，串流会继续（App 支持前台服务）。
5. 电脑浏览器打开 `http://<手机IP>:8080/stream` 确认能看到画面。

LensCast 也支持 ADB 广播启动（自动化），但首次必须从界面启动一次才能拿到相机前台权限；之后可用：

```bash
adb shell pm grant com.android.shell com.raulshma.lenscast.permission.AUTOMATION
adb shell am broadcast -a com.raulshma.lenscast.action.START_STREAM
```

## 第 3 步：电脑端验证帧率（关键，决定数据能不能用）

```bash
cd 遥操作项目
python -m scripts.check_phone_camera --url http://<手机IP>:8080/stream --seconds 15 --verbose
```

判据：
- **PASS**（≥25fps、帧间隔 max <200ms）→ 可以采集。
- FAIL（帧率低或抖动大）→ 降分辨率到 480×360，或确认手机和电脑都在 5GHz WiFi，或改用 USB 网络共享。

注意 URL 是 `/stream`（LensCast 的路径），不是 IP Webcam 的 `/video`。

## 第 4 步：接入采集器

测速 PASS 后，采集命令用：

```bash
python -m scripts.pico_record_act \
  --camera-url http://<手机IP>:8080/stream \
  --repo-id local/so101_box_vr --dataset-root data/so101_box_vr
```

## 已知边界

- 手机 IP 由 DHCP 分配，重启路由器后可能变；重采前在浏览器验证 `http://<手机IP>:8080/stream`。
- 长时间推流耗电快，请给手机接充电器。
- MIUI 12.5 的「特殊权限 → 自启动」里建议给 LensCast 打开，避免锁屏后被杀。
- 本说明基于 2026-11-17 实测：手机型号、IP、ADB 连接、MIUI 版本均已核实；安装步骤需你手动点一次授权（ADB 无法绕过 MIUI 安全策略）。
