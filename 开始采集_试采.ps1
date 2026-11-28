# 一键启动采集器（无界面版）。双击或在 PowerShell 里运行本脚本即可。
# 不写死任何机器路径/IP：
#   - Python 依次找 SO101_PYTHON -> .venv-so101-hardware -> .venv -> PATH
#   - 相机地址用 -CameraUrl 或环境变量 SO101_CAMERA_URL；都没有时自动扫描局域网
# 例： .\开始采集_试采.ps1 -CameraUrl http://<camera-ip>:8080/stream -Dataset so101_box_v2
param(
    [string]$CameraUrl = $env:SO101_CAMERA_URL,
    [string]$Dataset    = $(if ($env:SO101_DATASET) { $env:SO101_DATASET } else { 'so101_box_v1' })
)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot

# ---- 找一个装了 LeRobot 的 Python ---------------------------------------
$py = $env:SO101_PYTHON
if (-not $py) {
    foreach ($rel in @('.venv-so101-hardware\Scripts\python.exe', '.venv\Scripts\python.exe')) {
        $cand = Join-Path $PSScriptRoot $rel
        if (Test-Path -LiteralPath $cand) { $py = $cand; break }
    }
}
if (-not $py) {
    $cmd = Get-Command python -ErrorAction SilentlyContinue
    if ($cmd) { $py = $cmd.Source }
}
if (-not $py) {
    throw '找不到 Python。请安装 Python 3.10+ 与 LeRobot，或用 SO101_PYTHON 指定解释器。'
}
Write-Host "Python: $py"

# ---- 解析相机地址 -------------------------------------------------------
if (-not $CameraUrl) {
    Write-Host '未指定相机地址，扫描局域网寻找手机推流...'
    $found = & $py -m scripts.find_phone
    Write-Host $found
    if ($found -match 'LensCast @ (\d+\.\d+\.\d+\.\d+)') {
        $CameraUrl = "http://$($Matches[1]):8080/stream"
    } else {
        throw '未找到手机推流。请用 -CameraUrl 或 SO101_CAMERA_URL 直接指定地址。'
    }
}
Write-Host "相机 URL: $CameraUrl"
Write-Host "数据集目录: data/$Dataset （已存在则续采；换名字即新建）"
Write-Host "按键: s=开始 e=保存 r=丢弃 q=退出（单键无需回车）`n"

& $py -m scripts.pico_record_act --camera-url $CameraUrl `
    --repo-id "user/$Dataset" --dataset-root "data/$Dataset"
