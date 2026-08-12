# Clones the Cardputer companion firmware dependencies into lib_deps/.
# Only needed if ../cardputer_companion_starter/lib_deps is unavailable;
# compile.ps1 reuses the starter's dependency tree when lib_deps is absent.
$ErrorActionPreference = "Stop"
$deps = @(
  @{ Name = "M5Cardputer"; Url = "https://github.com/m5stack/M5Cardputer.git" },
  @{ Name = "M5Unified";   Url = "https://github.com/m5stack/M5Unified.git" },
  @{ Name = "M5GFX";       Url = "https://github.com/m5stack/M5GFX.git" },
  @{ Name = "TinyGPSPlus"; Url = "https://github.com/mikalhart/TinyGPSPlus.git" }
)
foreach ($dep in $deps) {
  $path = Join-Path "lib_deps" $dep.Name
  if (Test-Path $path) { Write-Output "SKIP $($dep.Name)"; continue }
  Write-Output "CLONE $($dep.Url)"
  git clone --depth 1 $dep.Url $path
  if ($LASTEXITCODE -ne 0) { throw "clone failed: $($dep.Url)" }
}
Write-Output "Done."
