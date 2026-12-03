# Builds astarioplanner.exe: web client (web/) -> ./dist (embedded) -> single binary.
# Releases for every platform are built by GitHub Actions (.github/workflows/release.yml).
$ErrorActionPreference = "Stop"
$here = $PSScriptRoot

# version: git tag/commit when available, else the date
$ErrorActionPreference = "Continue" # git writes to stderr when there's no commit yet
$version = (git -C $here describe --tags --always --dirty 2>$null) | Select-Object -First 1
$ErrorActionPreference = "Stop"
if (-not $version) { $version = "dev-" + (Get-Date -Format "yyyyMMdd") }

Push-Location (Join-Path $here "web")
try {
  if (-not (Test-Path node_modules)) { npm ci; if ($LASTEXITCODE -ne 0) { throw "npm ci failed" } }
  npm run build; if ($LASTEXITCODE -ne 0) { throw "web build failed" }
} finally { Pop-Location }

$dist = Join-Path $here "dist"
Get-ChildItem $dist -Exclude ".gitkeep" -ErrorAction SilentlyContinue | Remove-Item -Recurse -Force
Copy-Item -Recurse (Join-Path $here "web\dist\*") $dist

Push-Location $here
try {
  go build -trimpath -ldflags "-s -w -X main.version=$version" -o astarioplanner.exe .
  if ($LASTEXITCODE -ne 0) { throw "go build failed" }
  Write-Host "built $(Join-Path $here 'astarioplanner.exe') ($version)"
} finally { Pop-Location }
