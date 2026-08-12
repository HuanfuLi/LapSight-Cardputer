# Compiles the Cardputer companion firmware with the Arduino IDE CLI.
# The repo keeps the Wokwi-style sketch.ino name; arduino-cli requires the
# main file to match the sketch folder name, so this script builds a mirror
# sketch directory under the system temp folder and compiles that.
# Run from this directory:  powershell -ExecutionPolicy Bypass -File compile.ps1
# Requires: Arduino IDE 2.x installed (bundled arduino-cli), ESP32 core installed.
$ErrorActionPreference = "Stop"

$cli = Join-Path $env:LOCALAPPDATA "Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if (-not (Test-Path $cli)) { throw "arduino-cli not found at $cli" }

if (-not (Test-Path "lib_deps")) {
  Write-Warning "lib_deps missing - running fetch_libs.ps1"
  & powershell -ExecutionPolicy Bypass -File "fetch_libs.ps1"
}

$root = (Get-Location).Path
$name = Split-Path $root -Leaf
$mirrorName = "lapsight_cardputer_$name"
$mirror = Join-Path $env:TEMP $mirrorName
New-Item -ItemType Directory -Path $mirror -Force | Out-Null
# Stale .ino files in the mirror would be compiled together - clean first.
Get-ChildItem $mirror -Filter "*.ino" -ErrorAction SilentlyContinue | Remove-Item -Force
Copy-Item -Force "sketch.ino" (Join-Path $mirror "$mirrorName.ino")

# ESP32-S3 with USB CDC for serial diagnostics; 8 MB flash matches the
# Cardputer-Adv Stamp-S3A. M5Unified requires ARDUINO_USB_CDC_ON_BOOT=1.
& $cli compile `
  --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,USBMode=hwcdc,UploadSpeed=921600,FlashSize=8M,PartitionScheme=default_8MB" `
  --libraries "lib_deps" `
  --warnings all `
  --build-path (Join-Path $root "build") `
  $mirror

if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Output "Compile OK. Flash the USB-C download mode: power OFF, hold G0, power ON."
