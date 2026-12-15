# SC5 高功率补采（80~160 W 区间）
#
# 用法（在 firmware 目录下）：
#   powershell -ExecutionPolicy Bypass -File tools\capture_sc5_highpower.ps1
# 可选参数：
#   -Port COM21 -Seconds 150 -Target 160 -Trigger 0.25 -Out ..\out\vofa_sc5_high.bin
#
# 设计要点（来自之前踩过的坑）：
#   1. 限幅器必须保持在线（cap_power 目标值），撤掉限幅 + 持续大负载会触发裁判底盘断电
#   2. 不推墙：只用"满杆起步/急停"制造 100~160 W 的短时需求
#   3. 用 vofa 的 t_ms 通道校验真实帧率（23 通道 @100 Hz 约 83% 带宽占用）
#   4. 结束连发 3 次 vofa off，再读 info 校验——单次会被二进制流淹没
#   5. 端口异常立刻 break，避免刷屏
param(
    [string]$Port = 'COM21',
    [int]$Seconds = 150,
    [int]$Target = 160,
    [double]$Trigger = 0.25,
    [string]$Out = ''
)

$ErrorActionPreference = 'Stop'
if (-not $Out) {
    $Out = Join-Path (Split-Path -Parent $PSScriptRoot) '..\out\vofa_sc5_high.bin'
}

if (-not ([System.IO.Ports.SerialPort]::GetPortNames() -contains $Port)) {
    Write-Host "FAIL: $Port not present (DAP offline?)"
    exit 1
}
if (Test-Path $Out) { Remove-Item $Out -Force }

$sp = New-Object System.IO.Ports.SerialPort($Port, 115200, 'None', 8, 'One')
$sp.ReadTimeout = 400
$sp.DtrEnable = $true
$sp.RtsEnable = $true
$sp.Open()

function Clean([string]$t) {
    ($t -split "`n") | ForEach-Object { ($_ -replace '[^\x20-\x7E\[\]=:,./%+-]', '').Trim() } | Where-Object { $_ }
}
function Cmd([string]$c, [int]$ms) {
    $sp.DiscardInBuffer(); $sp.Write("$c`r"); Start-Sleep -Milliseconds $ms
    return Clean ($sp.ReadExisting())
}

# ---------- 配置 ----------
$null = Cmd 'sound off' 120
$null = Cmd 'poshold off' 120
$null = Cmd 'cap_gear off' 150
$null = Cmd 'cap_set 1 50' 150          # DATA[2]=50 W，超电开启（motor_power 才有效）
$null = Cmd "cap_power $Target" 300     # 限幅器保持在线，目标 160 W
$pre = Cmd 'cap_pwr_stat' 400
Write-Host ("pre: " + (($pre | Where-Object { $_ -match 'P_target' }) -join ' '))

# ---------- 等推杆 ----------
Write-Host "waiting for stick input (>$Trigger) ..."
$trig = $false
$until = (Get-Date).AddSeconds(180)
while ((Get-Date) -lt $until) {
    try {
        $sp.DiscardInBuffer(); $sp.Write("rc`r"); Start-Sleep -Milliseconds 200
        $m = [regex]::Match($sp.ReadExisting(),
            'sticks lx=([+-]?[\d.]+) ly=([+-]?[\d.]+) rx=([+-]?[\d.]+) ry=([+-]?[\d.]+) wheel=([+-]?[\d.]+)')
        if ($m.Success) {
            $p = 0.0
            for ($i = 1; $i -le 5; $i++) {
                $p = [math]::Max($p, [math]::Abs([double]$m.Groups[$i].Value))
            }
            if ($p -gt $Trigger) { $trig = $true; Write-Host "triggered peak=$p -> capture ${Seconds}s"; break }
        }
    } catch { Write-Host "serial error while waiting: $($_.Exception.Message)"; break }
}
if (-not $trig) { try { $sp.Close() } catch {}; Write-Host 'no stick input, aborted'; exit 1 }

# ---------- 采集 ----------
$sp.DiscardInBuffer(); $sp.Write("vofa on`r"); Start-Sleep -Milliseconds 800
if ($sp.BytesToRead -lt 800) {
    for ($i = 0; $i -lt 3; $i++) { $sp.Write("vofa off`r"); Start-Sleep -Milliseconds 350 }
    $sp.Close()
    Write-Host 'FAIL: vofa stream did not start'
    exit 1
}
$fs = [System.IO.File]::Create($Out)
$buf = New-Object byte[] 16384
$deadline = (Get-Date).AddSeconds($Seconds)
while ((Get-Date) -lt $deadline) {
    try {
        if ($sp.BytesToRead -gt 0) {
            $n = $sp.BaseStream.Read($buf, 0, [Math]::Min($buf.Length, $sp.BytesToRead))
            if ($n -gt 0) { $fs.Write($buf, 0, $n) }
        } else { Start-Sleep -Milliseconds 3 }
    } catch { Write-Host "capture interrupted: $($_.Exception.Message)"; break }
}
$fs.Close()

# ---------- 收尾 ----------
for ($i = 0; $i -lt 3; $i++) { $sp.Write("vofa off`r"); Start-Sleep -Milliseconds 400 }
$sp.DiscardInBuffer(); Start-Sleep -Milliseconds 400; $null = $sp.ReadExisting()
$info = Cmd 'info' 500
$null = Cmd 'cap_power 50' 200
$null = Cmd 'cap_set 1 50' 200
$null = Cmd 'sound on' 150
$sp.Close()

$kb = [math]::Round((Get-Item $Out).Length / 1024)
Write-Host "captured: $kb KB -> $Out"
Write-Host ("vofa: " + (($info | Where-Object { $_ -match 'vofa mode' }) -join ' '))
