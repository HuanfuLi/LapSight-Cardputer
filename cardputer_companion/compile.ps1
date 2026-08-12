# Compiles the Cardputer companion full firmware with the Arduino IDE CLI.
# The repo keeps the Wokwi-style sketch.ino name; arduino-cli requires the
# main file to match the sketch folder name, so this script builds a mirror
# sketch directory under the system temp folder and compiles that.
# Dependencies are shared with the starter firmware (../cardputer_companion_starter/lib_deps).
# Run from this directory:  powershell -ExecutionPolicy Bypass -File compile.ps1
$ErrorActionPreference = "Stop"

$cli = Join-Path $env:LOCALAPPDATA "Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if (-not (Test-Path $cli)) { throw "arduino-cli not found at $cli" }

$libs = "lib_deps"
if (-not (Test-Path $libs)) {
  $shared = Join-Path (Split-Path (Get-Location).Path -Parent) "cardputer_companion_starter\lib_deps"
  if (-not (Test-Path $shared)) {
    Write-Warning "lib_deps missing - running starter fetch_libs.ps1"
    & powershell -ExecutionPolicy Bypass -File (Join-Path (Split-Path $shared -Parent) "fetch_libs.ps1")
  }
  $libs = $shared
}

$root = (Get-Location).Path
$name = Split-Path $root -Leaf
$mirrorName = "lapsight_cardputer_$name"
$mirror = Join-Path $env:TEMP $mirrorName
New-Item -ItemType Directory -Path $mirror -Force | Out-Null
Get-ChildItem $mirror -Filter "*.ino" -ErrorAction SilentlyContinue | Remove-Item -Force
Copy-Item -Force "sketch.ino" (Join-Path $mirror "$mirrorName.ino")

& $cli compile `
  --fqbn "esp32:esp32:esp32s3:CDCOnBoot=cdc,USBMode=hwcdc,UploadSpeed=921600,FlashSize=8M,PartitionScheme=default_8MB" `
  --libraries $libs `
  --warnings all `
  --build-path (Join-Path $root "build") `
  $mirror

if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
Write-Output "Compile OK. Flash the USB-C download mode: power OFF, hold G0, power ON."
