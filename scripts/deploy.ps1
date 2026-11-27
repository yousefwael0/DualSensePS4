param(
    [string]$Ps4Ip = "",
    [int]$FtpPort = 2121,
    [int]$BinPort = 9090,
    [switch]$Install,
    [switch]$InstallOnly,
    [switch]$NoBuild,
    [switch]$StopOnly,
    [switch]$LogOnly,
    [int]$LogLines = 60
)

$ErrorActionPreference = "Stop"
$PROJECT = Split-Path -Parent $PSScriptRoot

if (-not $Ps4Ip) {
    $ipFile = Join-Path $PROJECT ".ps4ip"
    if (Test-Path $ipFile) {
        $Ps4Ip = (Get-Content $ipFile -Raw).Trim()
    }
}
if (-not $Ps4Ip) {
    Write-Error "PS4 IP not provided. Pass -Ps4Ip <ip> or write it to .ps4ip"
    exit 1
}

function Invoke-FtpUploadBytes([string]$RemotePath, [byte[]]$Bytes) {
    $uri = "ftp://${Ps4Ip}:${FtpPort}${RemotePath}"
    $req = [System.Net.FtpWebRequest]::Create($uri)
    $req.Method = [System.Net.WebRequestMethods+Ftp]::UploadFile
    $req.UseBinary = $true
    $req.UsePassive = $true
    $req.KeepAlive = $false
    $req.Timeout = 8000
    $req.ContentLength = $Bytes.Length
    $stream = $req.GetRequestStream()
    $stream.Write($Bytes, 0, $Bytes.Length)
    $stream.Close()
    $resp = $req.GetResponse()
    $resp.Close()
}

function Invoke-FtpDownloadText([string]$RemotePath) {
    $uri = "ftp://${Ps4Ip}:${FtpPort}${RemotePath}"
    $req = [System.Net.FtpWebRequest]::Create($uri)
    $req.Method = [System.Net.WebRequestMethods+Ftp]::DownloadFile
    $req.UseBinary = $true
    $req.UsePassive = $true
    $req.KeepAlive = $false
    $req.Timeout = 8000
    $resp = $req.GetResponse()
    $reader = New-Object System.IO.StreamReader($resp.GetResponseStream())
    $text = $reader.ReadToEnd()
    $reader.Close()
    $resp.Close()
    return $text
}

function Show-Ps4Log([int]$Tail) {
    try {
        $text = Invoke-FtpDownloadText "/data/dualsenseps4/dualsenseps4.log"
        Write-Host "=== /data/dualsenseps4/dualsenseps4.log (last $Tail lines) ===" -ForegroundColor Cyan
        $lines = $text -split "`r?`n"
        $lines | Select-Object -Last $Tail | ForEach-Object { Write-Host $_ }
    } catch {
        Write-Warning "Could not read /data/dualsenseps4/dualsenseps4.log: $($_.Exception.Message)"
    }
}

if ($LogOnly) {
    Show-Ps4Log -Tail $LogLines
    exit 0
}

if (-not $StopOnly -and -not $NoBuild) {
    Write-Host "=== Building DualSensePS4 ===" -ForegroundColor Cyan
    & "$PROJECT\build.ps1"
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}

$binPath = Join-Path $PROJECT "bin\dualsenseps4.bin"

if ($InstallOnly) {
    if (-not (Test-Path $binPath)) {
        Write-Error "Missing $binPath"
        exit 1
    }
    $payloadBytes = [System.IO.File]::ReadAllBytes($binPath)
    Write-Host "=== Installing payload to /data/payloads/dualsenseps4.bin ===" -ForegroundColor Cyan
    Invoke-FtpUploadBytes "/data/payloads/dualsenseps4.bin" $payloadBytes
    Write-Host "Installed ($($payloadBytes.Length) bytes). Reboot PS4 to load via GoldHEN AutoRun." -ForegroundColor Green
    exit 0
}

Write-Host "=== Stopping existing daemon on $Ps4Ip ===" -ForegroundColor Cyan
try {
    Invoke-FtpUploadBytes "/data/dualsenseps4/stop" ([System.Text.Encoding]::ASCII.GetBytes("1`n"))
    Start-Sleep -Milliseconds 900
} catch {
    Write-Warning "Could not write /data/dualsenseps4/stop (may be first run): $($_.Exception.Message)"
}

if ($StopOnly) {
    Write-Host "Stop signal sent." -ForegroundColor Green
    exit 0
}

if (-not (Test-Path $binPath)) {
    Write-Error "Missing $binPath"
    exit 1
}
$payloadBytes = [System.IO.File]::ReadAllBytes($binPath)

if ($Install) {
    Write-Host "=== Installing payload to /data/payloads/dualsenseps4.bin ===" -ForegroundColor Cyan
    Invoke-FtpUploadBytes "/data/payloads/dualsenseps4.bin" $payloadBytes
    Write-Host "Installed ($($payloadBytes.Length) bytes)." -ForegroundColor Green
}

Write-Host "=== Sending payload ($($payloadBytes.Length) bytes) to ${Ps4Ip}:${BinPort} ===" -ForegroundColor Cyan
$tcp = New-Object System.Net.Sockets.TcpClient
$tcp.SendTimeout = 8000
$tcp.Connect($Ps4Ip, $BinPort)
$ns = $tcp.GetStream()
$ns.Write($payloadBytes, 0, $payloadBytes.Length)
$ns.Flush()
$ns.Close()
$tcp.Close()
Write-Host "Payload sent!" -ForegroundColor Green

Start-Sleep -Seconds 2
Show-Ps4Log -Tail $LogLines
