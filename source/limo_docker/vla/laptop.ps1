# The VLA on this laptop, for the robot (README: The VLA on a laptop). In PowerShell, in this folder:
#   powershell -ExecutionPolicy Bypass -File laptop.ps1 -Robot 192.168.1.50    start; only that robot may connect
#   powershell -ExecutionPolicy Bypass -File laptop.ps1 -Stop                  stop, and close the firewall again
# -Model Q3_K_S | Q3_K_L | Q4_K_M    -GpuLayers 30 (less video memory, slower)
# Without them: what .env in this folder says (env.example: also another model repository), else Q3_K_S, all
param([string]$Robot = '', [string]$Model = '', [int]$GpuLayers = 0, [switch]$Stop)

Set-Location $PSScriptRoot
$compose = 'compose.yaml'
$rule = 'LIMO backup VLA'

# Windows asks for permission: only an administrator may change the firewall
function Invoke-AsAdmin($command) {
    Start-Process powershell -Verb RunAs -Wait -WindowStyle Hidden -ArgumentList '-NoProfile', '-Command', $command
}

if ($Stop) {
    docker compose -f $compose down
    if (Get-NetFirewallRule -DisplayName $rule -ErrorAction SilentlyContinue) {
        Invoke-AsAdmin "Remove-NetFirewallRule -DisplayName '$rule'"
    }
    exit
}

$address = $null
if ($Robot -and -not [Net.IPAddress]::TryParse($Robot, [ref]$address)) {
    Write-Host "-Robot must be an IP address like 192.168.1.50, not $Robot"
    exit 1
}
docker info --format '{{.ServerVersion}}' | Out-Null
if ($LASTEXITCODE -ne 0) { Write-Host 'Docker does not run: start Docker Desktop first'; exit 1 }

if ($Model) { $env:VLA_MODEL = $Model }             # given here: wins over .env
if ($GpuLayers -gt 0) { $env:VLA_GPU_LAYERS = $GpuLayers }
docker compose -f $compose up -d --build
if ($LASTEXITCODE -ne 0) { Write-Host 'The VLA could not be built or started, see above'; exit 1 }

if ($Robot) {
    $open = Get-NetFirewallRule -DisplayName $rule -ErrorAction SilentlyContinue | Get-NetFirewallAddressFilter
    if (-not $open -or $open.RemoteAddress -ne $Robot) {
        Write-Host "Opening port 8051 in the firewall for $Robot only (Windows asks for permission)"
        Invoke-AsAdmin ("Remove-NetFirewallRule -DisplayName '$rule' -ErrorAction SilentlyContinue; " +
            "New-NetFirewallRule -DisplayName '$rule' -Direction Inbound -Protocol TCP -LocalPort 8051 " +
            "-RemoteAddress $Robot -Action Allow")
    }
}

Write-Host 'Waiting for the model (the first time it downloads 3 GB) ...'
while ($true) {
    $ready = docker compose -f $compose logs --no-log-prefix vla | Select-String 'answer 0:' | Select-Object -Last 1
    if ($ready) { break }
    if (-not (docker compose -f $compose ps --status running --quiet vla)) {
        docker compose -f $compose logs --tail 30 vla
        Write-Host 'The VLA stopped. Out of video memory? Close other programs, or try -GpuLayers 28'
        exit 1
    }
    Start-Sleep -Seconds 3
}
Write-Host "Ready. $ready"
$ip = (Get-NetIPConfiguration | Where-Object { $_.IPv4DefaultGateway -and $_.NetAdapter.Status -eq 'Up' } |
    Select-Object -First 1).IPv4Address.IPAddress
Write-Host ''
Write-Host 'On the robot, in ~/limo_nav/source/limo_docker:'
Write-Host "  sed -i '/^LIGHTNAV_URL=/d' .env && echo LIGHTNAV_URL=ws://${ip}:8051 >> .env && docker compose up -d limo"
Write-Host 'Or put that address under Driving on the robot''s page.'
Write-Host 'Keep the laptop awake and on the same network. Its address can change when it reconnects.'
