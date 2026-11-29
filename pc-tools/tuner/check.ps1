#requires -Version 5.1
# 双击 检查串口状态.bat 运行，只读查询，不改任何东西。
$ErrorActionPreference = 'Continue'

Write-Host ''
Write-Host '  ===== 蓝牙串口自检 =====' -ForegroundColor Cyan
Write-Host ''

# 1. 系统串口
$ports = @([System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object)
if ($ports.Count -eq 0) {
    Write-Host '  串口列表: ' -NoNewline
    Write-Host '空（一个都没有）' -ForegroundColor Red
} else {
    Write-Host ('  串口列表: ' + ($ports -join ', ')) -ForegroundColor Green
}

# 2. 蓝牙串口协议驱动 —— 这个挂了，所有蓝牙 COM 口都会消失
$rf = Get-PnpDevice -Class Bluetooth -ErrorAction SilentlyContinue |
      Where-Object { $_.FriendlyName -match 'RFCOMM' } | Select-Object -First 1
if ($rf) {
    if ($rf.Status -eq 'OK') {
        Write-Host ('  RFCOMM 协议驱动: OK') -ForegroundColor Green
    } else {
        Write-Host ('  RFCOMM 协议驱动: ' + $rf.Status + '  (' + $rf.Problem + ')') -ForegroundColor Red
        Write-Host '    → 这个挂了，蓝牙虚拟串口会全部消失，网页/命令行都连不上' -ForegroundColor Yellow
        Write-Host '    → 修法见下面' -ForegroundColor Yellow
    }
} else {
    Write-Host '  RFCOMM 协议驱动: 没找到（蓝牙可能没开）' -ForegroundColor Yellow
}

# 3. HC-05 配对状态
$hc = Get-PnpDevice -Class Bluetooth -ErrorAction SilentlyContinue |
      Where-Object { $_.FriendlyName -match 'HC-05' } | Select-Object -First 1
if ($hc) {
    Write-Host ('  HC-05 配对: ' + $hc.Status) -ForegroundColor Green
} else {
    Write-Host '  HC-05 配对: 没找到（去系统设置里配对，PIN 1234）' -ForegroundColor Yellow
}

# 4. 蓝牙服务
$svc = Get-Service bthserv -ErrorAction SilentlyContinue
if ($svc) {
    if ($svc.Status -eq 'Running') {
        Write-Host '  蓝牙支持服务: 运行中' -ForegroundColor Green
    } else {
        Write-Host ('  蓝牙支持服务: ' + $svc.Status) -ForegroundColor Red
    }
}

Write-Host ''
Write-Host '  ---- 修法（需要管理员）----' -ForegroundColor Cyan
Write-Host '  ① 最快：设备管理器 → 蓝牙 → 找到 "Bluetooth Device (RFCOMM Protocol TDI)"'
Write-Host '     右键 禁用设备 → 是 → 再右键 启用设备'
Write-Host '  ② 或者直接用管理员 PowerShell 跑这两行：'
Write-Host '     Disable-PnpDevice -InstanceId "BTH\MS_RFCOMM\6&D9C1463&0&0" -Confirm:$false'
Write-Host '     Enable-PnpDevice  -InstanceId "BTH\MS_RFCOMM\6&D9C1463&0&0" -Confirm:$false'
Write-Host '  ③ 还不行就重启电脑（CM_PROB_FAILED_START 重启基本都恢复）'
Write-Host ''
Write-Host '  修好后：设备管理器 → 端口，应该重新出现'
Write-Host '  "蓝牙链接上的标准串行 (COMxx)"，那个就是调参要选的端口。'
Write-Host ''
Read-Host '  按回车关闭'
