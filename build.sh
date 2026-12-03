#!/bin/sh
# Builds astarioplanner (astarioplanner.exe on Windows): web client -> ./dist (embedded) -> single binary.
# Cross-compile e.g.: GOOS=linux GOARCH=amd64 ./build.sh
set -e
here=$(cd "$(dirname "$0")" && pwd)
version=$(git -C "$here" describe --tags --always --dirty 2>/dev/null || echo "dev-$(date +%Y%m%d)")
(cd "$here/web" && { [ -d node_modules ] || npm ci; } && npm run build)
find "$here/dist" -mindepth 1 ! -name .gitkeep -exec rm -rf {} + 2>/dev/null || true
cp -r "$here/web/dist/." "$here/dist/"
out=astarioplanner
[ "${GOOS:-$(go env GOOS)}" = "windows" ] && out=astarioplanner.exe
(cd "$here" && go build -trimpath -ldflags "-s -w -X main.version=$version" -o "$out" .)
echo "built $here/$out ($version)"
