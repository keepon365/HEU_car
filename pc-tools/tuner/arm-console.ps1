Param(
  [string]$Port = 'COM9',
  [int]$Baud = 9600
)

$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

function Read-Response {
  param([System.IO.Ports.SerialPort]$sp, [int]$QuietMs = 180, [int]$MaxMs = 2500)
  $out = ''
  $deadline = [DateTime]::Now.AddMilliseconds($MaxMs)
  while ([DateTime]::Now -lt $deadline) {
    if ($sp.BytesToRead -gt 0) {
      $out += $sp.ReadExisting()
      $deadline = [DateTime]::Now.AddMilliseconds($QuietMs)
    } else {
      Start-Sleep -Milliseconds 20
    }
  }
  return $out
}

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud)
$sp.Encoding = [System.Text.Encoding]::UTF8
$sp.ReadTimeout = 1000
$sp.WriteTimeout = 1000

Write-Host 'HEU_car 机械臂控制台'
Write-Host "端口 $Port @ $Baud"
Write-Host ''
Write-Host '选轴: B底座 S大臂 E前臂 G夹爪'
Write-Host '角度: B90 / S120 / E75 / G60  (上力并平滑转到目标角度)'
Write-Host '当前轴微调: + -  (±5°)   ++ -- (±15°)   ] [ (±1°)'
Write-Host '其他: P 回读姿态   X 全部急停泄力   D 当前轴泄力   M 全部回中   V15 缓动速度   ? 帮助'
Write-Host '退出: 输入 q'
Write-Host ''

try {
  $sp.Open()
  Write-Host '串口已打开。建议先发 X 确认全部泄力。'
  while ($true) {
    $line = Read-Host '角度/命令'
    if ($null -eq $line) { break }
    $line = $line.Trim()
    if ($line -eq '') { continue }
    if ($line -in @('q', 'Q', 'quit', 'exit')) { break }
    try {
      $sp.DiscardInBuffer()
      $sp.Write($line + "`n")
      $resp = Read-Response $sp
      if ($resp -ne '') { Write-Host $resp }
    } catch {
      Write-Host "串口错误: $($_.Exception.Message)"
      break
    }
  }
} finally {
  if ($sp.IsOpen) { $sp.Close() }
  $sp.Dispose()
  Write-Host '串口已关闭（舵机保持当前上力/泄力状态，不会自动回中）。'
}
