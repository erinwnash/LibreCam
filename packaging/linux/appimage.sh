#!/usr/bin/env bash
# Build an AppImage from a Release build. Needs linuxdeploy (and its Qt plugin) and appimagetool on
# PATH or in $TOOLS; neither is bundled. Without them it still makes the AppDir and says what is missing.
#   cmake --preset linux-release && cmake --build --preset linux-release
#   packaging/linux/appimage.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
build="${BUILD_DIR:-$repo/build/linux-release}"
appdir="${APPDIR:-$repo/build/LibreCam.AppDir}"

rm -rf "$appdir"
cmake --install "$build" --prefix "$appdir/usr"
install -D "$here/librecam.desktop" "$appdir/usr/share/applications/librecam.desktop"
install -D "$here/librecam.svg" "$appdir/usr/share/icons/hicolor/scalable/apps/librecam.svg"

missing=0
for tool in linuxdeploy appimagetool; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "missing: $tool (AppDir is at $appdir; install the tool and run again)" >&2
    missing=1
  fi
done
[ "$missing" = 0 ] || exit 3

cd "$repo/build"
DEPLOY_PLATFORM_THEMES=1 linuxdeploy --appdir "$appdir" --plugin qt \
  --desktop-file "$here/librecam.desktop" --icon-file "$here/librecam.svg" --output appimage
echo "AppImage written in $repo/build"
