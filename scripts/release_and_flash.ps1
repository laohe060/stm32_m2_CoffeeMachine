param(
    [Parameter(Mandatory = $true)]
    [string]$Tag,

    [ValidateSet("stm32", "esp32", "both")]
    [string]$Target = "stm32",

    [string]$Repo = "laohe060/stm32_m2_CoffeeMachine",
    [string]$NasShare = "\\192.168.6.242\nasdata\fw",
    [string]$NasHttp = "http://192.168.6.242:8090",
    [string]$EspIp = "192.168.6.108",
    [string]$Proxy = "",
    [switch]$SkipTagPush
)

$ErrorActionPreference = "Stop"

$gitProxyArgs = @()
$webProxyParams = @{}
if ($Proxy -and $Proxy.Trim().Length -gt 0) {
    $gitProxyArgs = @("-c", "http.proxy=$Proxy", "-c", "https.proxy=$Proxy")
    $webProxyParams = @{ Proxy = $Proxy }
    Write-Host "[CFG] Using proxy: $Proxy" -ForegroundColor DarkGray
}

if (-not $SkipTagPush) {
    Write-Host "[1/5] Pushing main and tag $Tag..." -ForegroundColor Cyan
    & git @gitProxyArgs push origin main
    if ($LASTEXITCODE -ne 0) { throw "git push origin main failed (exit $LASTEXITCODE)" }
    & git tag $Tag
    if ($LASTEXITCODE -ne 0) { throw "git tag $Tag failed (exit $LASTEXITCODE)" }
    & git @gitProxyArgs push origin $Tag
    if ($LASTEXITCODE -ne 0) { throw "git push origin $Tag failed (exit $LASTEXITCODE)" }
} else {
    Write-Host "[1/5] Skipping git tag push (using existing release $Tag)..." -ForegroundColor Yellow
}

Write-Host "[2/5] Waiting for GitHub Release $Tag..." -ForegroundColor Cyan
$relApi = "https://api.github.com/repos/$Repo/releases/tags/$Tag"
$rel = $null
for ($i = 0; $i -lt 30; $i++) {
    try {
        $rel = Invoke-RestMethod -Uri $relApi -TimeoutSec 10 @webProxyParams
        if ($rel -and $rel.assets.Count -gt 0) { break }
    } catch {
        Write-Host "  Waiting for release ($($i + 1)/30)..."
    }
    Start-Sleep -Seconds 10
}
if (-not $rel) { throw "Timed out waiting for GitHub Release $Tag" }

Write-Host "[3/5] Downloading firmware assets to $NasShare..." -ForegroundColor Cyan
$filesToGet = @()
if ($Target -eq "stm32" -or $Target -eq "both") { $filesToGet += "stm32_firmware.bin" }
if ($Target -eq "esp32" -or $Target -eq "both") { $filesToGet += "esp32_firmware.bin" }

foreach ($name in $filesToGet) {
    $dlUrl = "https://github.com/$Repo/releases/download/$Tag/$name"
    $dest = Join-Path $NasShare $name
    Write-Host "  GET $dlUrl -> $dest"
    Invoke-WebRequest -Uri $dlUrl -OutFile $dest -TimeoutSec 60 @webProxyParams
    $httpUrl = "$NasHttp/$name"
    curl.exe -fsSI --max-time 5 $httpUrl | Out-Null
    if ($LASTEXITCODE -ne 0) { throw "NAS HTTP check failed for $httpUrl" }
    Write-Host "  Verified HTTP 200 OK: $httpUrl" -ForegroundColor Green
}

if ($Target -eq "esp32" -or $Target -eq "both") {
    Write-Host "[4/5] Flashing ESP32 ($EspIp) via ElegantOTA..." -ForegroundColor Cyan
    $espBin = Join-Path $NasShare "esp32_firmware.bin"
    $md5 = (Get-FileHash -Algorithm MD5 -Path $espBin).Hash.ToLower()
    $start = curl.exe -fsS --retry 3 --retry-delay 2 --max-time 10 "http://$EspIp/ota/start?mode=fr&hash=$md5"
    if ($LASTEXITCODE -ne 0 -or $start -notmatch "OK") { throw "ESP32 OTA start failed: $start" }
    $up = curl.exe -fsS --max-time 90 -F "file=@$espBin;filename=esp32_firmware.bin" "http://$EspIp/ota/upload"
    if ($LASTEXITCODE -ne 0 -or $up -notmatch "OK") { throw "ESP32 OTA upload failed: $up" }
    Write-Host "  ESP32 OTA OK! Waiting 10s for reboot..." -ForegroundColor Green
    Start-Sleep -Seconds 10
    $st = curl.exe -fsS --max-time 5 "http://$EspIp/api/status"
    Write-Host "  ESP32 status: $st"
}

if ($Target -eq "stm32" -or $Target -eq "both") {
    Write-Host "[5/5] Flashing STM32 via ESP32 ($EspIp)..." -ForegroundColor Cyan
    $stmUrl = "$NasHttp/stm32_firmware.bin"
    $res = curl.exe -fsS --max-time 120 -X POST -d "url=$stmUrl" "http://$EspIp/api/stm32_flash"
    if ($LASTEXITCODE -ne 0) { throw "STM32 flash failed: $res" }
    Write-Host "  STM32 flash result: $res" -ForegroundColor Green
}

Write-Host "ALL DONE ($Tag -> $Target)!" -ForegroundColor Green
