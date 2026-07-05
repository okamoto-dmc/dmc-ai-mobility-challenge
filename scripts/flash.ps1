<#
  MACゲート付き書き込みヘルパー (Windows PowerShell 版)
  使い方:
    1回目: 各ボードを1枚ずつ繋いで   .\flash.ps1 id            … MACを表示（メモする）
    S3R-CAM :  .\flash.ps1 cam   <MAC>   … mimiclaw を app-flash（MAC一致時のみ）
    VoiceS3R:  .\flash.ps1 voice <MAC>   … ブリッジを書き込み（MAC一致時のみ）

  前提: Python + esptool (pip install esptool) / ESP-IDF環境 / Arduino CLI
        ARDUINO_CLI 環境変数で arduino-cli.exe のパスを指定可（未指定なら既定を探索）
  ポートは自動列挙(COMx)。ESP-IDF の idf.py はESP-IDF端末から実行してください。
#>
param(
  [Parameter(Mandatory=$true)][string]$Cmd,
  [string]$WantMac
)

$RepoRoot = Split-Path -Parent $PSScriptRoot
$IdfDir   = Join-Path $RepoRoot "firmware\s3rcam-mimiclaw"
$Ino      = Join-Path $RepoRoot "firmware\voices3r-bridge\ATOM_VoiceS3R_Motion_Bridge.ino"
$ArduinoCli = if ($env:ARDUINO_CLI) { $env:ARDUINO_CLI } else {
  "$env:LOCALAPPDATA\Programs\arduino-ide\resources\app\lib\backend\resources\arduino-cli.exe"
}

function Get-Ports {
  # COMポート一覧
  [System.IO.Ports.SerialPort]::GetPortNames() | Sort-Object
}
function Get-Mac($port) {
  $out = & python -m esptool --chip esp32s3 -p $port --before default_reset read_mac 2>$null
  ($out | Select-String -Pattern 'MAC:\s*([0-9a-fA-F:]+)' | Select-Object -First 1).Matches.Groups[1].Value
}

switch ($Cmd) {
  "id" {
    foreach ($p in Get-Ports) { "$p = $(Get-Mac $p)" }
    exit 0
  }
  default {
    if (-not $WantMac) { Write-Error "MACを指定してください（まず .\flash.ps1 id で確認）"; exit 1 }
    $port = $null
    foreach ($p in Get-Ports) { if ((Get-Mac $p) -eq $WantMac) { $port = $p } }
    if (-not $port) { Write-Error "MAC $WantMac のボードが見つかりません"; exit 1 }
    Write-Host "対象ポート: $port (MAC $WantMac)"

    switch ($Cmd) {
      "cam"   { Push-Location $IdfDir; & idf.py -p $port app-flash; Pop-Location }
      "voice" {
        & $ArduinoCli compile --fqbn esp32:esp32:m5stack_atoms3 --build-path "$env:TEMP\vb" $Ino
        & $ArduinoCli upload  --fqbn esp32:esp32:m5stack_atoms3 --port $port --input-dir "$env:TEMP\vb"
      }
      default { Write-Host "usage: flash.ps1 id | cam <MAC> | voice <MAC>"; exit 1 }
    }
  }
}
