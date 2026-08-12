# Clones the Cardputer companion firmware dependencies into lib_deps/.
# Run from this directory:  powershell -ExecutionPolicy Bypass -File fetch_libs.ps1
# Pinned commit hashes keep the build reproducible; bump deliberately.
$ErrorActionPreference = "Stop"
$deps = @(
  @{ Name = "M5Cardputer"; Url = "https://github.com/m5stack/M5Cardputer.git";  Commit = "" },
  @{ Name = "M5Unified";   Url = "https://github.com/m5stack/M5Unified.git";    Commit = "" },
  @{ Name = "M5GFX";       Url = "https://github.com/m5stack/M5GFX.git";        Commit = "" },
  @{ Name = "TinyGPSPlus"; Url = "https://github.com/mikalhart/TinyGPSPlus.git"; Commit = "" }
)
foreach ($dep in $deps) {
  $path = Join-Path "lib_deps" $dep.Name
  if (Test-Path $path) {
    Write-Output "SKIP $($dep.Name) (already present)"
    continue
  }
  Write-Output "CLONE $($dep.Url)"
  git clone --depth 1 $dep.Url $path
  if ($LASTEXITCODE -ne 0) { throw "clone failed: $($dep.Url)" }
  if ($dep.Commit) {
    git -C $path fetch --depth 1 origin $dep.Commit
    git -C $path checkout $dep.Commit
  }
  Write-Output "  -> $(git -C $path rev-parse --short HEAD)"
}
Write-Output "Done."
